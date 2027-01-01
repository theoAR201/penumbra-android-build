/*
    SPDX-License-Identifier: AGPL-3.0-or-later
    SPDX-FileCopyrightText: 2025-2026 Shomy
*/

//! C FFI layer around `penumbra-mtk` for use from Android (JNI).
//!
//! The host (Kotlin/Android USB Host API) installs a table of callbacks that
//! perform the actual USB transfers, then calls the exported functions.
//!
//! A single `Device` session is kept alive between calls because the MediaTek
//! Download Agent is a stateful session: after the DA is uploaded it stays
//! resident and handles all further commands on the same link.

use std::ffi::{c_char, c_int, CStr, CString};
use std::io::{Read, Write};
use std::ptr;
use std::sync::Mutex;
use std::time::Duration;

use penumbra::da::BootMode;
use penumbra::port::{ConnectionType, MtkPort};
use penumbra::{
    Device, DeviceBuilder, Error as PenumbraErr, PartitionKind, Result as PenumbraResult,
    StorageKind,
};

// ---------------------------------------------------------------------------
// FFI types
// ---------------------------------------------------------------------------

#[repr(C)]
pub struct PenumbraError {
    pub code: c_int,
    pub message: *mut c_char,
}

#[repr(C)]
pub struct PenumbraDeviceInfo {
    pub hw_code: u32,
    pub hw_subcode: u32,
    pub connection_type: c_int,
}

#[repr(C)]
pub struct PenumbraPartition {
    pub name: *mut c_char,
    pub size: u64,
    pub address: u64,
    pub kind: c_int,
}

/// Host-provided transport callbacks. All `user_data` values are opaque
/// pointers passed back unchanged; `usize` is used instead of `*mut c_void`
/// so the table is `Send + Sync` without unsafe impls.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PortCallbacks {
    pub user_data: usize,
    pub open: extern "C" fn(usize) -> c_int,
    pub close: extern "C" fn(usize) -> c_int,
    pub read_exact: extern "C" fn(usize, *mut u8, usize) -> isize,
    pub write_all: extern "C" fn(usize, *const u8, usize) -> c_int,
    pub flush: extern "C" fn(usize) -> c_int,
    pub set_timeout: extern "C" fn(usize, u64) -> c_int,
    pub get_timeout: extern "C" fn(usize) -> u64,
    pub connection_type: extern "C" fn(usize) -> c_int,
    pub set_connection_type: extern "C" fn(usize, c_int) -> c_int,
    pub ctrl_out: extern "C" fn(usize, u8, u8, u16, u16, *const u8, usize) -> c_int,
    pub ctrl_in: extern "C" fn(usize, u8, u8, u16, u16, *mut u8, usize) -> isize,
    pub get_baudrate: extern "C" fn(usize) -> u32,
    pub get_port_name: extern "C" fn(usize, *mut c_char, usize) -> c_int,
    pub reenumerate: extern "C" fn(usize, u16, u16) -> c_int,
}

// ---------------------------------------------------------------------------
// Global state
// ---------------------------------------------------------------------------

static CALLBACKS: Mutex<Option<PortCallbacks>> = Mutex::new(None);
static SESSION: Mutex<Option<Session>> = Mutex::new(None);

struct Session {
    // `device` must be declared first: Drop order is declaration order, and the
    // device borrows the da/pl/auth buffers below, so it has to die first.
    device: Device<'static, CallbackPort>,
    _da: Option<Box<[u8]>>,
    _pl: Option<Box<[u8]>>,
    _auth: Option<Box<[u8]>>,
}

// SAFETY: `Device` contains `Rc`-based `DevInfo` (not `Send`). Access is fully
// serialized through the global `SESSION` mutex, so the session is never
// touched by two threads at once; moving it between threads is safe.
unsafe impl Send for Session {}

// ---------------------------------------------------------------------------
// Callback-backed port
// ---------------------------------------------------------------------------

fn port_err(msg: &str) -> PenumbraErr {
    PenumbraErr::Io(std::io::Error::new(std::io::ErrorKind::Other, msg.to_string()))
}

struct CallbackPort {
    cb: PortCallbacks,
    closed: bool,
}

impl CallbackPort {
    fn new() -> Option<Self> {
        CALLBACKS.lock().ok().and_then(|g| *g).map(|cb| Self { cb, closed: false })
    }
}

impl Drop for CallbackPort {
    fn drop(&mut self) {
        if !self.closed {
            let _ = (self.cb.close)(self.cb.user_data);
            self.closed = true;
        }
    }
}

impl MtkPort for CallbackPort {
    fn open(&mut self) -> PenumbraResult<()> {
        if (self.cb.open)(self.cb.user_data) == 0 {
            Ok(())
        } else {
            Err(port_err("port open failed"))
        }
    }

    fn close(&mut self) -> PenumbraResult<()> {
        if self.closed {
            return Ok(());
        }
        self.closed = true;
        if (self.cb.close)(self.cb.user_data) == 0 {
            Ok(())
        } else {
            Err(port_err("port close failed"))
        }
    }

    fn reenumerate(&mut self, vid: u16, pid: u16) -> PenumbraResult<()> {
        if (self.cb.reenumerate)(self.cb.user_data, vid, pid) == 0 {
            Ok(())
        } else {
            Err(port_err("port reenumerate failed"))
        }
    }

    fn read_exact(&mut self, buf: &mut [u8]) -> PenumbraResult<usize> {
        let n = (self.cb.read_exact)(self.cb.user_data, buf.as_mut_ptr(), buf.len());
        if n < 0 { Err(port_err("port read failed")) } else { Ok(n as usize) }
    }

    fn write_all(&mut self, buf: &[u8]) -> PenumbraResult<()> {
        if (self.cb.write_all)(self.cb.user_data, buf.as_ptr(), buf.len()) == 0 {
            Ok(())
        } else {
            Err(port_err("port write failed"))
        }
    }

    fn flush(&mut self) -> PenumbraResult<()> {
        if (self.cb.flush)(self.cb.user_data) == 0 {
            Ok(())
        } else {
            Err(port_err("port flush failed"))
        }
    }

    fn get_baudrate(&self) -> u32 {
        (self.cb.get_baudrate)(self.cb.user_data)
    }

    fn get_port_name(&self) -> String {
        let mut buf = vec![0u8; 256];
        let n = (self.cb.get_port_name)(
            self.cb.user_data,
            buf.as_mut_ptr() as *mut c_char,
            buf.len(),
        );
        if n <= 0 {
            return "mtk-usb".to_string();
        }
        let len = (n as usize).min(buf.len());
        let len = buf[..len].iter().position(|&b| b == 0).unwrap_or(len);
        String::from_utf8_lossy(&buf[..len]).into_owned()
    }

    fn set_timeout(&mut self, timeout: Duration) -> PenumbraResult<()> {
        if (self.cb.set_timeout)(self.cb.user_data, timeout.as_millis() as u64) == 0 {
            Ok(())
        } else {
            Err(port_err("set_timeout failed"))
        }
    }

    fn get_timeout(&self) -> Duration {
        Duration::from_millis((self.cb.get_timeout)(self.cb.user_data))
    }

    fn connection_type(&self) -> ConnectionType {
        match (self.cb.connection_type)(self.cb.user_data) {
            1 => ConnectionType::Preloader,
            2 => ConnectionType::Da,
            _ => ConnectionType::Brom,
        }
    }

    fn set_connection_type(&mut self, connection_type: ConnectionType) -> PenumbraResult<()> {
        let v = match connection_type {
            ConnectionType::Brom => 0,
            ConnectionType::Preloader => 1,
            ConnectionType::Da => 2,
        };
        if (self.cb.set_connection_type)(self.cb.user_data, v) == 0 {
            Ok(())
        } else {
            Err(port_err("set_connection_type failed"))
        }
    }

    fn ctrl_out(&mut self, request_type: u8, request: u8, value: u16, index: u16, data: &[u8]) -> PenumbraResult<()> {
        let r = (self.cb.ctrl_out)(
            self.cb.user_data,
            request_type,
            request,
            value,
            index,
            data.as_ptr(),
            data.len(),
        );
        if r == 0 { Ok(()) } else { Err(port_err("ctrl_out failed")) }
    }

    fn ctrl_in(&mut self, request_type: u8, request: u8, value: u16, index: u16, len: usize) -> PenumbraResult<Vec<u8>> {
        let mut buf = vec![0u8; len];
        let n = (self.cb.ctrl_in)(
            self.cb.user_data,
            request_type,
            request,
            value,
            index,
            buf.as_mut_ptr(),
            len,
        );
        if n < 0 {
            return Err(port_err("ctrl_in failed"));
        }
        buf.truncate((n as usize).min(len));
        Ok(buf)
    }
}

// ---------------------------------------------------------------------------
// Error / helper plumbing
// ---------------------------------------------------------------------------

impl PenumbraError {
    fn ok() -> Self {
        Self { code: 0, message: ptr::null_mut() }
    }

    fn msg(message: String) -> Self {
        let cleaned = message.replace('\0', " ");
        let message = CString::new(cleaned).map(|c| c.into_raw()).unwrap_or(ptr::null_mut());
        Self { code: -1, message }
    }
}

fn write_error(out: *mut PenumbraError, message: String) {
    if !out.is_null() {
        unsafe { *out = PenumbraError::msg(message); }
    }
}

fn ffi(out_error: *mut PenumbraError, f: impl FnOnce() -> Result<(), String>) -> c_int {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
        Ok(Ok(())) => {
            if !out_error.is_null() {
                unsafe { *out_error = PenumbraError::ok(); }
            }
            0
        }
        Ok(Err(message)) => {
            write_error(out_error, message);
            -1
        }
        Err(_) => {
            write_error(out_error, "panic in penumbra-ffi".to_string());
            -1
        }
    }
}

fn with_session<T>(f: impl FnOnce(&mut Session) -> PenumbraResult<T>) -> Result<T, String> {
    let mut guard = SESSION.lock().map_err(|_| "session mutex poisoned".to_string())?;
    let session = guard.as_mut().ok_or_else(|| "not connected".to_string())?;
    f(session).map_err(|e| e.to_string())
}

fn make_buffer(data: *const u8, len: usize) -> Option<Box<[u8]>> {
    if data.is_null() || len == 0 {
        return None;
    }
    let slice = unsafe { std::slice::from_raw_parts(data, len) };
    Some(slice.to_vec().into_boxed_slice())
}

/// Creates a `'static` slice view into a boxed buffer.
///
/// SAFETY: the caller must keep the returned `Box` alive (stored in `Session`)
/// for at least as long as the slice is used. Moving the `Box` does not move
/// its heap allocation, so the pointer stays valid.
fn static_slice(buf: &Option<Box<[u8]>>) -> Option<&'static [u8]> {
    buf.as_ref().map(|b| unsafe { std::slice::from_raw_parts(b.as_ptr(), b.len()) })
}

// ---------------------------------------------------------------------------
// Exported API
// ---------------------------------------------------------------------------

/// Installs the host transport callbacks. Returns 0 on success.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_set_port_callbacks(callbacks: *const PortCallbacks) -> c_int {
    if callbacks.is_null() {
        return -1;
    }
    let cb = unsafe { *callbacks };
    match CALLBACKS.lock() {
        Ok(mut guard) => {
            *guard = Some(cb);
            0
        }
        Err(_) => -1,
    }
}

/// Connects to the device: opens the port, runs the BROM/Preloader handshake
/// (`Device::init`) and fills `out_info`. Does NOT upload the DA yet; call
/// `penumbra_enter_da_mode` for that.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_connect(
    da_data: *const u8,
    da_len: usize,
    pl_data: *const u8,
    pl_len: usize,
    auth_data: *const u8,
    auth_len: usize,
    out_info: *mut PenumbraDeviceInfo,
    out_error: *mut PenumbraError,
) -> c_int {
    ffi(out_error, || {
        let mut port = CallbackPort::new().ok_or_else(|| "port callbacks not set".to_string())?;
        <CallbackPort as MtkPort>::open(&mut port).map_err(|e| e.to_string())?;

        let da_buf = make_buffer(da_data, da_len);
        let pl_buf = make_buffer(pl_data, pl_len);
        let auth_buf = make_buffer(auth_data, auth_len);

        let da_slice = static_slice(&da_buf);
        let pl_slice = static_slice(&pl_buf);
        let auth_slice = static_slice(&auth_buf);

        let mut builder = DeviceBuilder::new(port);
        if let Some(s) = da_slice {
            builder = builder.with_da_data(s);
        }
        if let Some(s) = pl_slice {
            builder = builder.with_preloader(s);
        }
        if let Some(s) = auth_slice {
            builder = builder.with_auth(s);
        }

        let mut device = builder.build().map_err(|e| e.to_string())?;
        device.init().map_err(|e| e.to_string())?;

        let devinfo = device.devinfo();
        let info = PenumbraDeviceInfo {
            hw_code: devinfo.hw_code() as u32,
            hw_subcode: devinfo.hw_subcode() as u32,
            connection_type: match device.get_connection_type() {
                ConnectionType::Brom => 0,
                ConnectionType::Preloader => 1,
                ConnectionType::Da => 2,
            },
        };

        let mut guard = SESSION.lock().map_err(|_| "session mutex poisoned".to_string())?;
        *guard = Some(Session {
            device,
            _da: da_buf,
            _pl: pl_buf,
            _auth: auth_buf,
        });

        if !out_info.is_null() {
            unsafe { *out_info = info; }
        }
        Ok(())
    })
}

/// Uploads the DA (if the device is still in BROM/Preloader) and switches to
/// DA mode. Reports storage kind (0 unknown, 1 emmc, 2 ufs) and partition count.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_enter_da_mode(
    out_storage_kind: *mut c_int,
    out_partition_count: *mut c_int,
    out_error: *mut PenumbraError,
) -> c_int {
    ffi(out_error, || {
        let (storage_kind, count) = with_session(|s| {
            s.device.ensure_da_mode()?;
            let kind = match s.device.get_storage() {
                Some(StorageKind::Emmc(_)) => 1,
                Some(StorageKind::Ufs(_)) => 2,
                None => 0,
            };
            let count = s.device.partitions().len() as c_int;
            Ok((kind, count))
        })?;
        if !out_storage_kind.is_null() {
            unsafe { *out_storage_kind = storage_kind; }
        }
        if !out_partition_count.is_null() {
            unsafe { *out_partition_count = count; }
        }
        Ok(())
    })
}

/// Returns the partition list. Free with `penumbra_free_partitions`.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_get_partitions(
    out_partitions: *mut *mut PenumbraPartition,
    out_count: *mut c_int,
    out_error: *mut PenumbraError,
) -> c_int {
    ffi(out_error, || {
        let parts = with_session(|s| {
            s.device.ensure_da_mode()?;
            Ok(s.device.partitions())
        })?;

        let mut converted: Vec<PenumbraPartition> = Vec::with_capacity(parts.len());
        for p in parts {
            let name = CString::new(p.name.replace('\0', " "))
                .map(|c| c.into_raw())
                .unwrap_or(ptr::null_mut());
            let kind = match p.kind {
                PartitionKind::Emmc(_) => 0,
                PartitionKind::Ufs(_) => 1,
                PartitionKind::Unknown => 2,
            };
            converted.push(PenumbraPartition {
                name,
                size: p.size as u64,
                address: p.address,
                kind,
            });
        }

        let count = converted.len() as c_int;
        let boxed = converted.into_boxed_slice();
        let ptr = Box::into_raw(boxed) as *mut PenumbraPartition;

        if !out_partitions.is_null() {
            unsafe { *out_partitions = ptr; }
        }
        if !out_count.is_null() {
            unsafe { *out_count = count; }
        }
        Ok(())
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_free_partitions(partitions: *mut PenumbraPartition, count: c_int) {
    if partitions.is_null() || count <= 0 {
        return;
    }
    let mut boxed = unsafe { Box::from_raw(ptr::slice_from_raw_parts_mut(partitions, count as usize)) };
    for p in boxed.iter_mut() {
        if !p.name.is_null() {
            unsafe { drop(CString::from_raw(p.name)); }
            p.name = ptr::null_mut();
        }
    }
    drop(boxed);
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_free_error(error: *mut PenumbraError) {
    if error.is_null() {
        return;
    }
    unsafe {
        if !(*error).message.is_null() {
            drop(CString::from_raw((*error).message));
            (*error).message = ptr::null_mut();
        }
    }
}

struct CallbackWriter {
    write_fp: extern "C" fn(usize, i64, *const u8, usize) -> isize,
    user_data: usize,
    handle: i64,
    close_fp: Option<extern "C" fn(usize, i64) -> c_int>,
}

impl Write for CallbackWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let n = (self.write_fp)(self.user_data, self.handle, buf.as_ptr(), buf.len());
        if n < 0 {
            Err(std::io::Error::new(std::io::ErrorKind::Other, "callback write failed"))
        } else {
            Ok((n as usize).min(buf.len()))
        }
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl Drop for CallbackWriter {
    fn drop(&mut self) {
        if let Some(close) = self.close_fp {
            let _ = close(self.user_data, self.handle);
        }
    }
}

struct CallbackReader {
    read_fp: extern "C" fn(usize, i64, *mut u8, usize) -> isize,
    user_data: usize,
    handle: i64,
    close_fp: Option<extern "C" fn(usize, i64) -> c_int>,
}

impl Read for CallbackReader {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let n = (self.read_fp)(self.user_data, self.handle, buf.as_mut_ptr(), buf.len());
        if n < 0 {
            Err(std::io::Error::new(std::io::ErrorKind::Other, "callback read failed"))
        } else {
            Ok((n as usize).min(buf.len()))
        }
    }
}

impl Drop for CallbackReader {
    fn drop(&mut self) {
        if let Some(close) = self.close_fp {
            let _ = close(self.user_data, self.handle);
        }
    }
}

/// Reads a partition, streaming data to the `write` callback and progress to
/// the `progress` callback. `handle` is passed through unchanged to `write_fp`
/// (e.g. a file descriptor opened by the host).
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_read_partition(
    name: *const c_char,
    handle: i64,
    write_fp: extern "C" fn(usize, i64, *const u8, usize) -> isize,
    write_ud: usize,
    progress_fp: extern "C" fn(usize, usize, usize),
    progress_ud: usize,
    out_error: *mut PenumbraError,
) -> c_int {
    ffi(out_error, || {
        if name.is_null() {
            return Err("name is null".to_string());
        }
        let name = unsafe { CStr::from_ptr(name) }
            .to_str()
            .map_err(|_| "invalid partition name".to_string())?;
        let writer = CallbackWriter { write_fp, user_data: write_ud, handle, close_fp: None };
        let mut progress = move |current: usize, total: usize| {
            progress_fp(progress_ud, current, total);
        };
        with_session(|s| s.device.read_partition(name, writer, &mut progress))
    })
}

/// Writes a partition from the `read` callback (returns bytes read, 0 at EOF).
/// `handle` is passed through unchanged to `read_fp`.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_write_partition(
    name: *const c_char,
    size: u64,
    handle: i64,
    read_fp: extern "C" fn(usize, i64, *mut u8, usize) -> isize,
    read_ud: usize,
    progress_fp: extern "C" fn(usize, usize, usize),
    progress_ud: usize,
    out_error: *mut PenumbraError,
) -> c_int {
    ffi(out_error, || {
        if name.is_null() {
            return Err("name is null".to_string());
        }
        let name = unsafe { CStr::from_ptr(name) }
            .to_str()
            .map_err(|_| "invalid partition name".to_string())?;
        let reader = CallbackReader { read_fp, user_data: read_ud, handle, close_fp: None };
        let mut progress = move |current: usize, total: usize| {
            progress_fp(progress_ud, current, total);
        };
        with_session(|s| s.device.write_partition(name, size as usize, reader, &mut progress))
    })
}

/// Erases (formats) a partition.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_erase_partition(
    name: *const c_char,
    progress_fp: extern "C" fn(usize, usize, usize),
    progress_ud: usize,
    out_error: *mut PenumbraError,
) -> c_int {
    ffi(out_error, || {
        if name.is_null() {
            return Err("name is null".to_string());
        }
        let name = unsafe { CStr::from_ptr(name) }
            .to_str()
            .map_err(|_| "invalid partition name".to_string())?;
        let mut progress = move |current: usize, total: usize| {
            progress_fp(progress_ud, current, total);
        };
        with_session(|s| s.device.erase_partition(name, &mut progress))
    })
}

/// Flashes using a scatter file. The host supplies callbacks to open/read/close
/// input images and open/write/close output files (readback).
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_flash_scatter(
    scatter_data: *const u8,
    scatter_len: usize,
    open_read: extern "C" fn(usize, *const c_char, *mut u64) -> i64,
    read_fp: extern "C" fn(usize, i64, *mut u8, usize) -> isize,
    close_read: extern "C" fn(usize, i64) -> c_int,
    open_write: extern "C" fn(usize, *const c_char) -> i64,
    write_fp: extern "C" fn(usize, i64, *const u8, usize) -> isize,
    close_write: extern "C" fn(usize, i64) -> c_int,
    io_ud: usize,
    progress_fp: extern "C" fn(usize, usize, usize),
    progress_ud: usize,
    out_error: *mut PenumbraError,
) -> c_int {
    ffi(out_error, || {
        if scatter_data.is_null() || scatter_len == 0 {
            return Err("scatter data is empty".to_string());
        }
        let scatter_bytes = unsafe { std::slice::from_raw_parts(scatter_data, scatter_len) };
        let scatter = std::str::from_utf8(scatter_bytes)
            .map_err(|_| "scatter data is not UTF-8".to_string())?;

        let reader_source = move |file_name: &str| -> PenumbraResult<(CallbackReader, usize)> {
            let c_name = CString::new(file_name)
                .map_err(|_| port_err("invalid file name"))?;
            let mut size: u64 = 0;
            let handle = open_read(io_ud, c_name.as_ptr(), &mut size);
            if handle < 0 {
                return Err(port_err("failed to open scatter input file"));
            }
            Ok((
                CallbackReader {
                    read_fp,
                    user_data: io_ud,
                    handle,
                    close_fp: Some(close_read),
                },
                size as usize,
            ))
        };

        let writer_sink = move |file_name: &str| -> PenumbraResult<CallbackWriter> {
            let c_name = CString::new(file_name)
                .map_err(|_| port_err("invalid file name"))?;
            let handle = open_write(io_ud, c_name.as_ptr());
            if handle < 0 {
                return Err(port_err("failed to open scatter output file"));
            }
            Ok(CallbackWriter {
                write_fp,
                user_data: io_ud,
                handle,
                close_fp: Some(close_write),
            })
        };

        let mut progress = move |current: usize, total: usize| {
            progress_fp(progress_ud, current, total);
        };

        with_session(|s| {
            s.device.flash_scatter(
                scatter,
                reader_source,
                writer_sink,
                &mut progress,
            )
        })
    })
}

/// Reboots the device. Mode: 0 Normal, 1 Fastboot, 2 Meta, 3 Test, 4 HomeScreen.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_reboot(mode: c_int, out_error: *mut PenumbraError) -> c_int {
    ffi(out_error, || {
        let boot_mode = match mode {
            1 => BootMode::Fastboot,
            2 => BootMode::Meta,
            3 => BootMode::Test,
            4 => BootMode::HomeScreen,
            _ => BootMode::Normal,
        };
        with_session(|s| s.device.reboot(boot_mode))
    })
}

/// Powers down the device / closes the DA session.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_shutdown(out_error: *mut PenumbraError) -> c_int {
    ffi(out_error, || with_session(|s| s.device.shutdown()))
}

/// Drops the session (and closes the port via its Drop impl).
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_close() -> c_int {
    match SESSION.lock() {
        Ok(mut guard) => {
            *guard = None;
            0
        }
        Err(_) => -1,
    }
}

/// Drops the session and clears the callback table.
#[unsafe(no_mangle)]
pub extern "C" fn penumbra_reset() -> c_int {
    let _ = SESSION.lock().map(|mut g| *g = None);
    let _ = CALLBACKS.lock().map(|mut g| *g = None);
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn penumbra_get_version() -> *const c_char {
    static VERSION: std::sync::OnceLock<CString> = std::sync::OnceLock::new();
    VERSION
        .get_or_init(|| CString::new(env!("CARGO_PKG_VERSION")).unwrap())
        .as_ptr()
}

// ---------------------------------------------------------------------------
// JNI entry points (Android)
//
// rustc's cdylib link hides symbols that do not come from Rust (the C bridge
// in src/bridge.c), so these thin Rust stubs export the JNI names the JVM
// looks up and forward to the real implementation in C.
// ---------------------------------------------------------------------------

#[cfg(target_os = "android")]
mod jni_bridge {
    use std::ffi::c_void;

    unsafe extern "C" {
        fn lion_jni_setCallbacks(env: *mut c_void, thiz: *mut c_void, host: *mut c_void) -> i32;
        fn lion_jni_connect(
            env: *mut c_void,
            thiz: *mut c_void,
            da: *mut c_void,
            pl: *mut c_void,
            auth: *mut c_void,
            out_info: *mut c_void,
        ) -> i32;
        fn lion_jni_enterDaMode(env: *mut c_void, thiz: *mut c_void, out: *mut c_void) -> i32;
        fn lion_jni_getPartitions(env: *mut c_void, thiz: *mut c_void) -> *mut c_void;
        fn lion_jni_readPartition(
            env: *mut c_void,
            thiz: *mut c_void,
            name: *mut c_void,
            handle: i64,
        ) -> i32;
        fn lion_jni_writePartition(
            env: *mut c_void,
            thiz: *mut c_void,
            name: *mut c_void,
            size: i64,
            handle: i64,
        ) -> i32;
        fn lion_jni_erasePartition(
            env: *mut c_void,
            thiz: *mut c_void,
            name: *mut c_void,
        ) -> i32;
        fn lion_jni_flashScatter(
            env: *mut c_void,
            thiz: *mut c_void,
            scatter: *mut c_void,
        ) -> i32;
        fn lion_jni_reboot(env: *mut c_void, thiz: *mut c_void, mode: i32) -> i32;
        fn lion_jni_shutdown(env: *mut c_void, thiz: *mut c_void) -> i32;
        fn lion_jni_closeSession(env: *mut c_void, thiz: *mut c_void) -> i32;
        fn lion_jni_reset(env: *mut c_void, thiz: *mut c_void) -> i32;
        fn lion_jni_lastError(env: *mut c_void, thiz: *mut c_void) -> *mut c_void;
        fn lion_jni_version(env: *mut c_void, thiz: *mut c_void) -> *mut c_void;
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_setCallbacks(
        env: *mut c_void,
        thiz: *mut c_void,
        host: *mut c_void,
    ) -> i32 {
        unsafe { lion_jni_setCallbacks(env, thiz, host) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_connect(
        env: *mut c_void,
        thiz: *mut c_void,
        da: *mut c_void,
        pl: *mut c_void,
        auth: *mut c_void,
        out_info: *mut c_void,
    ) -> i32 {
        unsafe { lion_jni_connect(env, thiz, da, pl, auth, out_info) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_enterDaMode(
        env: *mut c_void,
        thiz: *mut c_void,
        out: *mut c_void,
    ) -> i32 {
        unsafe { lion_jni_enterDaMode(env, thiz, out) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_getPartitions(
        env: *mut c_void,
        thiz: *mut c_void,
    ) -> *mut c_void {
        unsafe { lion_jni_getPartitions(env, thiz) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_readPartition(
        env: *mut c_void,
        thiz: *mut c_void,
        name: *mut c_void,
        handle: i64,
    ) -> i32 {
        unsafe { lion_jni_readPartition(env, thiz, name, handle) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_writePartition(
        env: *mut c_void,
        thiz: *mut c_void,
        name: *mut c_void,
        size: i64,
        handle: i64,
    ) -> i32 {
        unsafe { lion_jni_writePartition(env, thiz, name, size, handle) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_erasePartition(
        env: *mut c_void,
        thiz: *mut c_void,
        name: *mut c_void,
    ) -> i32 {
        unsafe { lion_jni_erasePartition(env, thiz, name) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_flashScatter(
        env: *mut c_void,
        thiz: *mut c_void,
        scatter: *mut c_void,
    ) -> i32 {
        unsafe { lion_jni_flashScatter(env, thiz, scatter) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_reboot(
        env: *mut c_void,
        thiz: *mut c_void,
        mode: i32,
    ) -> i32 {
        unsafe { lion_jni_reboot(env, thiz, mode) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_shutdown(
        env: *mut c_void,
        thiz: *mut c_void,
    ) -> i32 {
        unsafe { lion_jni_shutdown(env, thiz) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_closeSession(
        env: *mut c_void,
        thiz: *mut c_void,
    ) -> i32 {
        unsafe { lion_jni_closeSession(env, thiz) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_reset(
        env: *mut c_void,
        thiz: *mut c_void,
    ) -> i32 {
        unsafe { lion_jni_reset(env, thiz) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_lastError(
        env: *mut c_void,
        thiz: *mut c_void,
    ) -> *mut c_void {
        unsafe { lion_jni_lastError(env, thiz) }
    }

    #[unsafe(no_mangle)]
    pub extern "system" fn Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_version(
        env: *mut c_void,
        thiz: *mut c_void,
    ) -> *mut c_void {
        unsafe { lion_jni_version(env, thiz) }
    }
}