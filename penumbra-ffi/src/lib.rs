/*
    SPDX-License-Identifier: AGPL-3.0-or-later
    SPDX-FileCopyrightText: 2025-2026 Shomy
*/

use std::ffi::{c_char, c_int, c_uint, c_ulong, c_ushort, c_void, CStr, CString};
use std::os::raw::c_long;
use std::ptr;
use std::sync::{Mutex, OnceLock};

use libc::{size_t, ssize_t};
use penumbra::{
    da::{BootMode, DaProtocolParams, DownloadProtocol},
    port::{ConnectionType, MtkPort},
    device::DeviceBuilder,
    error::Result as PenumbraResult,
    DevInfo, Partition, PartitionKind, StorageType,
};

static PORT_CALLBACKS: OnceLock<Mutex<Option<PortCallbacks>>> = OnceLock::new();

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct PenumbraError {
    pub code: c_int,
    pub message: *mut c_char,
}

impl PenumbraError {
    fn ok() -> Self {
        Self { code: 0, message: ptr::null_mut() }
    }

    fn from_error(err: penumbra::Error) -> Self {
        let msg = CString::new(err.to_string()).unwrap();
        Self { code: -1, message: msg.into_raw() }
    }

    fn from_str(msg: &str) -> Self {
        let msg = CString::new(msg).unwrap();
        Self { code: -1, message: msg.into_raw() }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct PenumbraDeviceInfo {
    pub hw_code: c_uint,
    pub hw_code_str: *mut c_char,
    pub storage_type: c_int,
    pub storage_type_str: *mut c_char,
    pub partition_count: c_int,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct PenumbraPartition {
    pub name: *mut c_char,
    pub start_addr: c_ulong,
    pub size: c_ulong,
    pub kind: c_int,
    pub is_download: bool,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct PenumbraScatterPartition {
    pub name: *mut c_char,
    pub file: *mut c_char,
    pub start_addr: c_ulong,
    pub size: c_ulong,
    pub is_download: bool,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct PortCallbacks {
    pub user_data: *mut c_void,
    pub open: extern "C" fn(user_data: *mut c_void) -> c_int,
    pub close: extern "C" fn(user_data: *mut c_void) -> c_int,
    pub read_exact: extern "C" fn(user_data: *mut c_void, buf: *mut u8, len: size_t) -> ssize_t,
    pub write_all: extern "C" fn(user_data: *mut c_void, buf: *const u8, len: size_t) -> c_int,
    pub flush: extern "C" fn(user_data: *mut c_void) -> c_int,
    pub set_timeout: extern "C" fn(user_data: *mut c_void, timeout_ms: c_uint) -> c_int,
    pub get_timeout: extern "C" fn(user_data: *mut c_void) -> c_uint,
    pub connection_type: extern "C" fn(user_data: *mut c_void) -> c_int,
    pub set_connection_type: extern "C" fn(user_data: *mut c_void, conn_type: c_int) -> c_int,
    pub ctrl_out: extern "C" fn(user_data: *mut c_void, req_type: u8, req: u8, value: c_ushort, index: c_ushort, data: *const u8, len: size_t) -> c_int,
    pub ctrl_in: extern "C" fn(user_data: *mut c_void, req_type: u8, req: u8, value: c_ushort, index: c_ushort, out_data: *mut u8, len: size_t) -> ssize_t,
    pub get_baudrate: extern "C" fn(user_data: *mut c_void) -> c_uint,
    pub get_port_name: extern "C" fn(user_data: *mut c_void, out_buf: *mut c_char, buf_len: size_t) -> c_int,
    pub reenumerate: extern "C" fn(user_data: *mut c_void, vid: c_ushort, pid: c_ushort) -> c_int,
}

struct CallbackPort {
    callbacks: PortCallbacks,
}

impl CallbackPort {
    fn new() -> Option<Self> {
        let guard = PORT_CALLBACKS.get()?.lock().ok()?;
        guard.clone().map(|cb| Self { callbacks: cb })
    }
}

impl MtkPort for CallbackPort {
    fn open(&mut self) -> PenumbraResult<()> {
        let ret = (self.callbacks.open)(self.callbacks.user_data);
        if ret == 0 { Ok(()) } else { Err(penumbra::Error::Port("open failed".into())) }
    }

    fn close(&mut self) -> PenumbraResult<()> {
        let ret = (self.callbacks.close)(self.callbacks.user_data);
        if ret == 0 { Ok(()) } else { Err(penumbra::Error::Port("close failed".into())) }
    }

    fn reenumerate(&mut self, vid: u16, pid: u16) -> PenumbraResult<()> {
        let ret = (self.callbacks.reenumerate)(self.callbacks.user_data, vid, pid);
        if ret == 0 { Ok(()) } else { Err(penumbra::Error::Port("reenumerate failed".into())) }
    }

    fn read_exact(&mut self, buf: &mut [u8]) -> PenumbraResult<usize> {
        let ret = (self.callbacks.read_exact)(self.callbacks.user_data, buf.as_mut_ptr(), buf.len());
        if ret >= 0 { Ok(ret as usize) } else { Err(penumbra::Error::Port("read failed".into())) }
    }

    fn write_all(&mut self, buf: &[u8]) -> PenumbraResult<()> {
        let ret = (self.callbacks.write_all)(self.callbacks.user_data, buf.as_ptr(), buf.len());
        if ret == 0 { Ok(()) } else { Err(penumbra::Error::Port("write failed".into())) }
    }

    fn flush(&mut self) -> PenumbraResult<()> {
        let ret = (self.callbacks.flush)(self.callbacks.user_data);
        if ret == 0 { Ok(()) } else { Err(penumbra::Error::Port("flush failed".into())) }
    }

    fn get_baudrate(&self) -> u32 {
        (self.callbacks.get_baudrate)(self.callbacks.user_data)
    }

    fn get_port_name(&self) -> String {
        let mut buf = vec![0u8; 256];
        let ret = (self.callbacks.get_port_name)(self.callbacks.user_data, buf.as_mut_ptr() as *mut c_char, buf.len());
        if ret >= 0 {
            let len = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
            String::from_utf8_lossy(&buf[..len]).to_string()
        } else {
            "unknown".to_string()
        }
    }

    fn set_timeout(&mut self, timeout: std::time::Duration) -> PenumbraResult<()> {
        let ret = (self.callbacks.set_timeout)(self.callbacks.user_data, timeout.as_millis() as c_uint);
        if ret == 0 { Ok(()) } else { Err(penumbra::Error::Port("set_timeout failed".into())) }
    }

    fn get_timeout(&self) -> std::time::Duration {
        std::time::Duration::from_millis((self.callbacks.get_timeout)(self.callbacks.user_data) as u64)
    }

    fn connection_type(&self) -> ConnectionType {
        match (self.callbacks.connection_type)(self.callbacks.user_data) {
            0 => ConnectionType::Brom,
            1 => ConnectionType::Preloader,
            2 => ConnectionType::Da,
            _ => ConnectionType::Brom,
        }
    }

    fn set_connection_type(&mut self, conn_type: ConnectionType) -> PenumbraResult<()> {
        let ret = (self.callbacks.set_connection_type)(self.callbacks.user_data, conn_type as c_int);
        if ret == 0 { Ok(()) } else { Err(penumbra::Error::Port("set_connection_type failed".into())) }
    }

    fn ctrl_out(
        &mut self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
    ) -> PenumbraResult<()> {
        let ret = (self.callbacks.ctrl_out)(
            self.callbacks.user_data,
            request_type,
            request,
            value,
            index,
            data.as_ptr(),
            data.len(),
        );
        if ret == 0 { Ok(()) } else { Err(penumbra::Error::Port("ctrl_out failed".into())) }
    }

    fn ctrl_in(
        &mut self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
        len: usize,
    ) -> PenumbraResult<Vec<u8>> {
        let mut buf = vec![0u8; len];
        let ret = (self.callbacks.ctrl_in)(
            self.callbacks.user_data,
            request_type,
            request,
            value,
            index,
            buf.as_mut_ptr(),
            len,
        );
        if ret >= 0 {
            buf.truncate(ret as usize);
            Ok(buf)
        } else {
            Err(penumbra::Error::Port("ctrl_in failed".into()))
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_set_port_callbacks(callbacks: *const PortCallbacks) -> PenumbraError {
    if callbacks.is_null() {
        return PenumbraError::from_str("null callbacks");
    }
    let callbacks = unsafe { &*callbacks };
    let lock = PORT_CALLBACKS.get_or_init(|| Mutex::new(None));
    let mut guard = lock.lock().unwrap();
    *guard = Some(callbacks.clone());
    PenumbraError::ok()
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_connect(vid: c_ushort, pid: c_ushort, out_info: *mut PenumbraDeviceInfo) -> PenumbraError {
    let Some(mut port) = CallbackPort::new() else {
        return PenumbraError::from_str("port callbacks not set");
    };

    let mut device_builder = DeviceBuilder::new();
    device_builder = device_builder.vid_pid(vid as u16, pid as u16);

    let device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => return PenumbraError::from_error(e),
    };

    let hw_code = device.hw_code().unwrap_or(0);
    let storage_type = device.get_storage_type(&mut port) as c_int;

    let hw_code_str = CString::new(format!("0x{:04X}", hw_code)).unwrap().into_raw();
    let storage_type_str = CString::new(format!("{:?}", storage_type)).unwrap().into_raw();

    unsafe {
        (*out_info) = PenumbraDeviceInfo {
            hw_code,
            hw_code_str,
            storage_type,
            storage_type_str,
            partition_count: device.partitions(&mut port).len() as c_int,
        };
    }

    PenumbraError::ok()
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_upload_da(da_data: *const u8, da_len: size_t, out_error: *mut PenumbraError) -> c_int {
    let Some(mut port) = CallbackPort::new() else {
        unsafe { *out_error = PenumbraError::from_str("port callbacks not set"); return -1; }
    };

    let da_slice = unsafe { std::slice::from_raw_parts(da_data, da_len) };
    let mut da_entry = match penumbra::hacc::DaEntry::new(da_slice) {
        Ok(e) => e,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let mut device_builder = DeviceBuilder::new();
    let mut device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let protocol = device.get_download_protocol(&mut port);
    let mut protocol = match protocol {
        Ok(p) => p,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    match protocol.upload_da(&mut port, &mut da_entry) {
        Ok(()) => {
            unsafe { *out_error = PenumbraError::ok(); }
            0
        }
        Err(e) => {
            unsafe { *out_error = PenumbraError::from_error(e); }
            -1
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_read_partition(
    name: *const c_char,
    writer: extern "C" fn(user_data: *mut c_void, data: *const u8, len: size_t) -> c_int,
    user_data: *mut c_void,
    progress: extern "C" fn(user_data: *mut c_void, current: c_ulong, total: c_ulong) -> c_int,
    progress_user_data: *mut c_void,
    out_error: *mut PenumbraError,
) -> c_int {
    let Some(mut port) = CallbackPort::new() else {
        unsafe { *out_error = PenumbraError::from_str("port callbacks not set"); return -1; }
    };

    let name = unsafe { CStr::from_ptr(name).to_str().unwrap() };

    let mut device_builder = DeviceBuilder::new();
    let mut device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let protocol = device.get_download_protocol(&mut port);
    let mut protocol = match protocol {
        Ok(p) => p,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    struct WriterWrapper<F> {
        f: F,
        user_data: *mut c_void,
    }

    impl<F: FnMut(&[u8]) -> c_int> penumbra::traits::Writer for WriterWrapper<F> {
        fn write(&mut self, buf: &[u8]) -> PenumbraResult<usize> {
            let ret = (self.f)(self.user_data, buf.as_ptr(), buf.len());
            if ret == 0 { Ok(buf.len()) } else { Err(penumbra::Error::Port("writer failed".into())) }
        }
        fn flush(&mut self) -> PenumbraResult<()> { Ok(()) }
    }

    struct ProgressWrapper<F> {
        f: F,
        user_data: *mut c_void,
    }

    impl<F: FnMut(usize, usize) -> c_int> penumbra::traits::ProgressCallback for ProgressWrapper<F> {
        fn call(&mut self, current: usize, total: usize) {
            (self.f)(self.user_data, current as c_ulong, total as c_ulong);
        }
    }

    let writer_wrapper = WriterWrapper { f: move |data| writer(user_data, data.as_ptr(), data.len()), user_data };
    let progress_wrapper = ProgressWrapper { f: move |cur, tot| progress(progress_user_data, cur as c_ulong, tot as c_ulong), user_data: progress_user_data };

    match protocol.read_partition(&mut port, name, writer_wrapper, progress_wrapper) {
        Ok(()) => { unsafe { *out_error = PenumbraError::ok(); } 0 }
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); } -1 }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_write_partition(
    name: *const c_char,
    size: c_ulong,
    reader: extern "C" fn(user_data: *mut c_void, buf: *mut u8, len: size_t) -> ssize_t,
    user_data: *mut c_void,
    progress: extern "C" fn(user_data: *mut c_void, current: c_ulong, total: c_ulong) -> c_int,
    progress_user_data: *mut c_void,
    out_error: *mut PenumbraError,
) -> c_int {
    let Some(mut port) = CallbackPort::new() else {
        unsafe { *out_error = PenumbraError::from_str("port callbacks not set"); return -1; }
    };

    let name = unsafe { CStr::from_ptr(name).to_str().unwrap() };

    let mut device_builder = DeviceBuilder::new();
    let mut device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let protocol = device.get_download_protocol(&mut port);
    let mut protocol = match protocol {
        Ok(p) => p,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    struct ReaderWrapper<F> {
        f: F,
        user_data: *mut c_void,
    }

    impl<F: FnMut(&mut [u8]) -> ssize_t> penumbra::traits::Reader for ReaderWrapper<F> {
        fn read(&mut self, buf: &mut [u8]) -> PenumbraResult<usize> {
            let ret = (self.f)(self.user_data, buf.as_mut_ptr(), buf.len());
            if ret >= 0 { Ok(ret as usize) } else { Err(penumbra::Error::Port("reader failed".into())) }
        }
    }

    struct ProgressWrapper<F> {
        f: F,
        user_data: *mut c_void,
    }

    impl<F: FnMut(usize, usize) -> c_int> penumbra::traits::ProgressCallback for ProgressWrapper<F> {
        fn call(&mut self, current: usize, total: usize) {
            (self.f)(self.user_data, current as c_ulong, total as c_ulong);
        }
    }

    let reader_wrapper = ReaderWrapper { f: move |buf| reader(user_data, buf.as_mut_ptr(), buf.len()), user_data };
    let progress_wrapper = ProgressWrapper { f: move |cur, tot| progress(progress_user_data, cur as c_ulong, tot as c_ulong), user_data: progress_user_data };

    match protocol.write_partition(&mut port, name, size as usize, reader_wrapper, progress_wrapper) {
        Ok(()) => { unsafe { *out_error = PenumbraError::ok(); } 0 }
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); } -1 }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_erase_partition(
    name: *const c_char,
    progress: extern "C" fn(user_data: *mut c_void, current: c_ulong, total: c_ulong) -> c_int,
    progress_user_data: *mut c_void,
    out_error: *mut PenumbraError,
) -> c_int {
    let Some(mut port) = CallbackPort::new() else {
        unsafe { *out_error = PenumbraError::from_str("port callbacks not set"); return -1; }
    };

    let name = unsafe { CStr::from_ptr(name).to_str().unwrap() };

    let mut device_builder = DeviceBuilder::new();
    let mut device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let protocol = device.get_download_protocol(&mut port);
    let mut protocol = match protocol {
        Ok(p) => p,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    struct ProgressWrapper<F> {
        f: F,
        user_data: *mut c_void,
    }

    impl<F: FnMut(usize, usize) -> c_int> penumbra::traits::ProgressCallback for ProgressWrapper<F> {
        fn call(&mut self, current: usize, total: usize) {
            (self.f)(self.user_data, current as c_ulong, total as c_ulong);
        }
    }

    let progress_wrapper = ProgressWrapper { f: move |cur, tot| progress(progress_user_data, cur as c_ulong, tot as c_ulong), user_data: progress_user_data };

    match protocol.format_partition(&mut port, name, progress_wrapper) {
        Ok(()) => { unsafe { *out_error = PenumbraError::ok(); } 0 }
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); } -1 }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_flash_scatter(
    scatter_data: *const u8,
    scatter_len: size_t,
    reader: extern "C" fn(user_data: *mut c_void, filename: *const c_char, buf: *mut u8, len: size_t) -> ssize_t,
    reader_user_data: *mut c_void,
    writer: extern "C" fn(user_data: *mut c_void, data: *const u8, len: size_t) -> c_int,
    writer_user_data: *mut c_void,
    progress: extern "C" fn(user_data: *mut c_void, current: c_ulong, total: c_ulong) -> c_int,
    progress_user_data: *mut c_void,
    out_error: *mut PenumbraError,
) -> c_int {
    let Some(mut port) = CallbackPort::new() else {
        unsafe { *out_error = PenumbraError::from_str("port callbacks not set"); return -1; }
    };

    let scatter_str = unsafe { std::str::from_utf8_unchecked(std::slice::from_raw_parts(scatter_data, scatter_len)) };

    let mut device_builder = DeviceBuilder::new();
    let mut device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let protocol = device.get_download_protocol(&mut port);
    let mut protocol = match protocol {
        Ok(p) => p,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    struct ScatterReader<F> {
        f: F,
        user_data: *mut c_void,
    }

    impl<F> penumbra::traits::ReaderSource for ScatterReader<F>
    where
        F: FnMut(&str, &mut [u8]) -> ssize_t,
    {
        type Reader = ScatterReaderInner<F>;

        fn open(&mut self, name: &str) -> PenumbraResult<Self::Reader> {
            Ok(ScatterReaderInner { f: &mut self.f, name: name.to_string(), user_data: self.user_data })
        }
    }

    struct ScatterReaderInner<'a, F> {
        f: &'a mut F,
        name: String,
        user_data: *mut c_void,
    }

    impl<'a, F: FnMut(&str, &mut [u8]) -> ssize_t> penumbra::traits::Reader for ScatterReaderInner<'a, F> {
        fn read(&mut self, buf: &mut [u8]) -> PenumbraResult<usize> {
            let c_name = CString::new(&self.name).unwrap();
            let ret = (self.f)(c_name.as_ptr(), buf.as_mut_ptr(), buf.len());
            if ret >= 0 { Ok(ret as usize) } else { Err(penumbra::Error::Port("scatter reader failed".into())) }
        }
    }

    struct WriterWrapper<F> {
        f: F,
        user_data: *mut c_void,
    }

    impl<F: FnMut(&[u8]) -> c_int> penumbra::traits::Writer for WriterWrapper<F> {
        fn write(&mut self, buf: &[u8]) -> PenumbraResult<usize> {
            let ret = (self.f)(buf);
            if ret == 0 { Ok(buf.len()) } else { Err(penumbra::Error::Port("writer failed".into())) }
        }
        fn flush(&mut self) -> PenumbraResult<()> { Ok(()) }
    }

    struct ProgressWrapper<F> {
        f: F,
        user_data: *mut c_void,
    }

    impl<F: FnMut(usize, usize) -> c_int> penumbra::traits::ProgressCallback for ProgressWrapper<F> {
        fn call(&mut self, current: usize, total: usize) {
            (self.f)(self.user_data, current as c_ulong, total as c_ulong);
        }
    }

    let reader_wrapper = ScatterReader {
        f: move |name, buf| {
            let c_name = CString::new(name).unwrap();
            reader(reader_user_data, c_name.as_ptr(), buf.as_mut_ptr(), buf.len())
        },
        user_data: reader_user_data,
    };
    let writer_wrapper = WriterWrapper { f: move |data| writer(writer_user_data, data.as_ptr(), data.len()), user_data: writer_user_data };
    let progress_wrapper = ProgressWrapper { f: move |cur, tot| progress(progress_user_data, cur as c_ulong, tot as c_ulong), user_data: progress_user_data };

    match protocol.flash_scatter(&mut port, scatter_str, reader_wrapper, writer_wrapper, progress_wrapper) {
        Ok(()) => { unsafe { *out_error = PenumbraError::ok(); } 0 }
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); } -1 }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_get_partitions(
    out_partitions: *mut *mut PenumbraPartition,
    out_count: *mut c_int,
    out_error: *mut PenumbraError,
) -> c_int {
    let Some(mut port) = CallbackPort::new() else {
        unsafe { *out_error = PenumbraError::from_str("port callbacks not set"); return -1; }
    };

    let mut device_builder = DeviceBuilder::new();
    let mut device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let partitions = device.partitions(&mut port);
    let count = partitions.len();

    let mut c_partitions: Vec<PenumbraPartition> = Vec::with_capacity(count);
    for p in partitions {
        let name = CString::new(p.name).unwrap().into_raw();
        c_partitions.push(PenumbraPartition {
            name,
            start_addr: p.start as c_ulong,
            size: p.size as c_ulong,
            kind: p.kind as c_int,
            is_download: p.is_download,
        });
    }

    let ptr = c_partitions.as_mut_ptr();
    std::mem::forget(c_partitions);

    unsafe {
        *out_partitions = ptr;
        *out_count = count as c_int;
        *out_error = PenumbraError::ok();
    }
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_free_partitions(partitions: *mut PenumbraPartition, count: c_int) {
    if partitions.is_null() || count <= 0 { return; }
    let slice = unsafe { std::slice::from_raw_parts_mut(partitions, count as usize) };
    for p in slice {
        if !p.name.is_null() {
            unsafe { drop(CString::from_raw(p.name)); }
        }
    }
    unsafe { drop(Vec::from_raw_parts(partitions, count as usize, count as usize)); }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_free_device_info(info: *mut PenumbraDeviceInfo) {
    if info.is_null() { return; }
    unsafe {
        if !(*info).hw_code_str.is_null() { drop(CString::from_raw((*info).hw_code_str)); }
        if !(*info).storage_type_str.is_null() { drop(CString::from_raw((*info).storage_type_str)); }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_free_error(error: *mut PenumbraError) {
    if error.is_null() { return; }
    unsafe {
        if !(*error).message.is_null() { drop(CString::from_raw((*error).message)); }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_reboot(mode: c_int, out_error: *mut PenumbraError) -> c_int {
    let Some(mut port) = CallbackPort::new() else {
        unsafe { *out_error = PenumbraError::from_str("port callbacks not set"); return -1; }
    };

    let mut device_builder = DeviceBuilder::new();
    let mut device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let protocol = device.get_download_protocol(&mut port);
    let mut protocol = match protocol {
        Ok(p) => p,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let boot_mode = match mode {
        0 => BootMode::Normal,
        1 => BootMode::Fastboot,
        2 => BootMode::Meta,
        _ => BootMode::Normal,
    };

    match protocol.reboot(&mut port, boot_mode) {
        Ok(()) => { unsafe { *out_error = PenumbraError::ok(); } 0 }
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); } -1 }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_shutdown(out_error: *mut PenumbraError) -> c_int {
    let Some(mut port) = CallbackPort::new() else {
        unsafe { *out_error = PenumbraError::from_str("port callbacks not set"); return -1; }
    };

    let mut device_builder = DeviceBuilder::new();
    let mut device = match device_builder.build_with_port(&mut port) {
        Ok(d) => d,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    let protocol = device.get_download_protocol(&mut port);
    let mut protocol = match protocol {
        Ok(p) => p,
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); return -1; } }
    };

    match protocol.shutdown(&mut port) {
        Ok(()) => { unsafe { *out_error = PenumbraError::ok(); } 0 }
        Err(e) => { unsafe { *out_error = PenumbraError::from_error(e); } -1 }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_get_version() -> *const c_char {
    static VERSION: OnceLock<CString> = OnceLock::new();
    VERSION.get_or_init(|| CString::new(env!("CARGO_PKG_VERSION")).unwrap()).as_ptr()
}