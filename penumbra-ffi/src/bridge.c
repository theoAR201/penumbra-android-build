/*
    SPDX-License-Identifier: AGPL-3.0-or-later
    SPDX-FileCopyrightText: 2025-2026 Shomy
*/

/*
 * JNI bridge between the Kotlin/Android host (PenumbraNative + PenumbraHost)
 * and the C FFI exported by penumbra-ffi/src/lib.rs.
 *
 * Compiled into the same libpenumbra_da.so by build.rs (see cc crate).
 * All JNI entry points are looked up by the JVM by symbol name, so the method
 * names here must match io.github.theoar201.liontool.backend.nonroot.PenumbraNative.
 */

#include <jni.h>
#include <pthread.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <android/log.h>

#define LOG_TAG "PenumbraJNI"
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

/* ---- C FFI declarations (must match penumbra-ffi/src/lib.rs) ---- */

typedef struct PenumbraError {
    int32_t code;
    char *message;
} PenumbraError;

typedef struct PenumbraDeviceInfo {
    uint32_t hw_code;
    uint32_t hw_subcode;
    int32_t connection_type;
} PenumbraDeviceInfo;

typedef struct PenumbraPartition {
    char *name;
    uint64_t size;
    uint64_t address;
    int32_t kind;
} PenumbraPartition;

typedef struct PortCallbacks {
    size_t user_data;
    int (*open)(size_t);
    int (*close)(size_t);
    intptr_t (*read_exact)(size_t, uint8_t *, size_t);
    int (*write_all)(size_t, const uint8_t *, size_t);
    int (*flush)(size_t);
    int (*set_timeout)(size_t, uint64_t);
    uint64_t (*get_timeout)(size_t);
    int (*connection_type)(size_t);
    int (*set_connection_type)(size_t, int);
    int (*ctrl_out)(size_t, uint8_t, uint8_t, uint16_t, uint16_t, const uint8_t *, size_t);
    intptr_t (*ctrl_in)(size_t, uint8_t, uint8_t, uint16_t, uint16_t, uint8_t *, size_t);
    uint32_t (*get_baudrate)(size_t);
    int (*get_port_name)(size_t, char *, size_t);
    int (*reenumerate)(size_t, uint16_t, uint16_t);
} PortCallbacks;

extern int penumbra_set_port_callbacks(const PortCallbacks *callbacks);
extern int penumbra_connect(const uint8_t *da_data, size_t da_len,
                            const uint8_t *pl_data, size_t pl_len,
                            const uint8_t *auth_data, size_t auth_len,
                            PenumbraDeviceInfo *out_info, PenumbraError *out_error);
extern int penumbra_enter_da_mode(int *out_storage_kind, int *out_partition_count,
                                  PenumbraError *out_error);
extern int penumbra_get_partitions(PenumbraPartition **out_partitions, int *out_count,
                                   PenumbraError *out_error);
extern void penumbra_free_partitions(PenumbraPartition *partitions, int count);
extern void penumbra_free_error(PenumbraError *error);
extern int penumbra_read_partition(const char *name, int64_t handle,
                                   intptr_t (*write_fp)(size_t, int64_t, const uint8_t *, size_t),
                                   size_t write_ud,
                                   void (*progress_fp)(size_t, size_t, size_t),
                                   size_t progress_ud, PenumbraError *out_error);
extern int penumbra_write_partition(const char *name, uint64_t size, int64_t handle,
                                    intptr_t (*read_fp)(size_t, int64_t, uint8_t *, size_t),
                                    size_t read_ud,
                                    void (*progress_fp)(size_t, size_t, size_t),
                                    size_t progress_ud, PenumbraError *out_error);
extern int penumbra_erase_partition(const char *name,
                                    void (*progress_fp)(size_t, size_t, size_t),
                                    size_t progress_ud, PenumbraError *out_error);
extern int penumbra_flash_scatter(const uint8_t *scatter_data, size_t scatter_len,
                                  int64_t (*open_read)(size_t, const char *, uint64_t *),
                                  intptr_t (*read_fp)(size_t, int64_t, uint8_t *, size_t),
                                  int (*close_read)(size_t, int64_t),
                                  int64_t (*open_write)(size_t, const char *),
                                  intptr_t (*write_fp)(size_t, int64_t, const uint8_t *, size_t),
                                  int (*close_write)(size_t, int64_t),
                                  size_t io_ud,
                                  void (*progress_fp)(size_t, size_t, size_t),
                                  size_t progress_ud, PenumbraError *out_error);
extern int penumbra_reboot(int mode, PenumbraError *out_error);
extern int penumbra_shutdown(PenumbraError *out_error);
extern int penumbra_close(void);
extern int penumbra_reset(void);
extern const char *penumbra_get_version(void);

/* ---- Global JNI state ---- */

static JavaVM *g_vm = NULL;
static jobject g_host = NULL;
static jclass g_partition_cls = NULL;
static jmethodID g_partition_ctor = NULL;

static struct {
    jmethodID open;
    jmethodID close;
    jmethodID readExact;
    jmethodID writeAll;
    jmethodID flush;
    jmethodID setTimeout;
    jmethodID getTimeout;
    jmethodID getConnectionType;
    jmethodID setConnectionType;
    jmethodID ctrlOut;
    jmethodID ctrlIn;
    jmethodID getBaudrate;
    jmethodID getPortName;
    jmethodID reenumerate;
    jmethodID progress;
    jmethodID openRead;
    jmethodID fileSize;
    jmethodID readChunk;
    jmethodID closeRead;
    jmethodID openWrite;
    jmethodID writeChunk;
    jmethodID closeWrite;
} m;

static pthread_mutex_t g_err_lock = PTHREAD_MUTEX_INITIALIZER;
static char *g_last_error = NULL;

static void set_last_error(const char *msg) {
    char *copy = strdup(msg ? msg : "unknown error");
    pthread_mutex_lock(&g_err_lock);
    free(g_last_error);
    g_last_error = copy;
    pthread_mutex_unlock(&g_err_lock);
}

static void store_error(PenumbraError *err) {
    set_last_error(err && err->message ? err->message : "unknown error");
    if (err) {
        penumbra_free_error(err);
        err->message = NULL;
    }
}

static JNIEnv *get_env(void) {
    if (!g_vm) return NULL;
    JNIEnv *env = NULL;
    jint rc = (*g_vm)->GetEnv(g_vm, (void **)&env, JNI_VERSION_1_6);
    if (rc == JNI_OK) return env;
    if (rc == JNI_EDETACHED) {
        if ((*g_vm)->AttachCurrentThread(g_vm, (void **)&env, NULL) == JNI_OK) return env;
    }
    return NULL;
}

static int clear_exception(JNIEnv *env, const char *where) {
    if ((*env)->ExceptionCheck(env)) {
        (*env)->ExceptionDescribe(env);
        (*env)->ExceptionClear(env);
        LOGE("Java exception in %s", where);
        return 1;
    }
    return 0;
}

static int get_mid(JNIEnv *env, jclass cls, const char *name, const char *sig,
                   jmethodID *out) {
    *out = (*env)->GetMethodID(env, cls, name, sig);
    if (*out == NULL) {
        clear_exception(env, name);
        LOGE("Missing PenumbraHost method %s%s", name, sig);
        return -1;
    }
    return 0;
}

/* ---- Transport callbacks (called from Rust) ---- */

static int cb_open(size_t ud) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    jint r = (*env)->CallIntMethod(env, g_host, m.open);
    if (clear_exception(env, "open")) return -1;
    return (int)r;
}

static int cb_close(size_t ud) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    jint r = (*env)->CallIntMethod(env, g_host, m.close);
    if (clear_exception(env, "close")) return -1;
    return (int)r;
}

static intptr_t cb_read_exact(size_t ud, uint8_t *buf, size_t len) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    if ((*env)->PushLocalFrame(env, 4) != 0) return -1;
    jobject bb = (*env)->NewDirectByteBuffer(env, (void *)buf, (jlong)len);
    intptr_t r = -1;
    if (bb != NULL) {
        jint n = (*env)->CallIntMethod(env, g_host, m.readExact, bb, (jint)len);
        if (!clear_exception(env, "readExact")) r = (intptr_t)n;
    }
    (*env)->PopLocalFrame(env, NULL);
    return r;
}

static int cb_write_all(size_t ud, const uint8_t *buf, size_t len) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    if ((*env)->PushLocalFrame(env, 4) != 0) return -1;
    jobject bb = (*env)->NewDirectByteBuffer(env, (void *)buf, (jlong)len);
    jint r = -1;
    if (bb != NULL) {
        r = (*env)->CallIntMethod(env, g_host, m.writeAll, bb, (jint)len);
        if (clear_exception(env, "writeAll")) r = -1;
    }
    (*env)->PopLocalFrame(env, NULL);
    return (int)r;
}

static int cb_flush(size_t ud) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    jint r = (*env)->CallIntMethod(env, g_host, m.flush);
    if (clear_exception(env, "flush")) return -1;
    return (int)r;
}

static int cb_set_timeout(size_t ud, uint64_t ms) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    jint r = (*env)->CallIntMethod(env, g_host, m.setTimeout, (jlong)ms);
    if (clear_exception(env, "setTimeout")) return -1;
    return (int)r;
}

static uint64_t cb_get_timeout(size_t ud) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return 0;
    jlong r = (*env)->CallLongMethod(env, g_host, m.getTimeout);
    if (clear_exception(env, "getTimeout")) return 0;
    return (uint64_t)r;
}

static int cb_connection_type(size_t ud) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return 0;
    jint r = (*env)->CallIntMethod(env, g_host, m.getConnectionType);
    if (clear_exception(env, "getConnectionType")) return 0;
    return (int)r;
}

static int cb_set_connection_type(size_t ud, int type) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    jint r = (*env)->CallIntMethod(env, g_host, m.setConnectionType, (jint)type);
    if (clear_exception(env, "setConnectionType")) return -1;
    return (int)r;
}

static int cb_ctrl_out(size_t ud, uint8_t req_type, uint8_t req, uint16_t value,
                       uint16_t index, const uint8_t *data, size_t len) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    if ((*env)->PushLocalFrame(env, 4) != 0) return -1;
    jobject bb = data && len ? (*env)->NewDirectByteBuffer(env, (void *)data, (jlong)len) : NULL;
    jint r = (*env)->CallIntMethod(env, g_host, m.ctrlOut, (jint)req_type, (jint)req,
                                   (jint)value, (jint)index, bb, (jint)len);
    if (clear_exception(env, "ctrlOut")) r = -1;
    (*env)->PopLocalFrame(env, NULL);
    return (int)r;
}

static intptr_t cb_ctrl_in(size_t ud, uint8_t req_type, uint8_t req, uint16_t value,
                           uint16_t index, uint8_t *buf, size_t len) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    if ((*env)->PushLocalFrame(env, 4) != 0) return -1;
    jobject bb = buf && len ? (*env)->NewDirectByteBuffer(env, (void *)buf, (jlong)len) : NULL;
    jint n = (*env)->CallIntMethod(env, g_host, m.ctrlIn, (jint)req_type, (jint)req,
                                   (jint)value, (jint)index, bb, (jint)len);
    intptr_t r = clear_exception(env, "ctrlIn") ? -1 : (intptr_t)n;
    (*env)->PopLocalFrame(env, NULL);
    return r;
}

static uint32_t cb_get_baudrate(size_t ud) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return 0;
    jint r = (*env)->CallIntMethod(env, g_host, m.getBaudrate);
    if (clear_exception(env, "getBaudrate")) return 0;
    return (uint32_t)r;
}

static int cb_get_port_name(size_t ud, char *out, size_t out_len) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host || !out || out_len == 0) return -1;
    if ((*env)->PushLocalFrame(env, 4) != 0) return -1;
    int result = -1;
    jstring js = (jstring)(*env)->CallObjectMethod(env, g_host, m.getPortName);
    if (!clear_exception(env, "getPortName") && js != NULL) {
        const char *utf = (*env)->GetStringUTFChars(env, js, NULL);
        if (utf != NULL) {
            size_t n = strlen(utf);
            if (n >= out_len) n = out_len - 1;
            memcpy(out, utf, n);
            out[n] = '\0';
            (*env)->ReleaseStringUTFChars(env, js, utf);
            result = (int)n;
        }
    }
    (*env)->PopLocalFrame(env, NULL);
    return result;
}

static int cb_reenumerate(size_t ud, uint16_t vid, uint16_t pid) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    jint r = (*env)->CallIntMethod(env, g_host, m.reenumerate, (jint)vid, (jint)pid);
    if (clear_exception(env, "reenumerate")) return -1;
    return (int)r;
}

static void cb_progress(size_t ud, size_t current, size_t total) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return;
    if ((*env)->PushLocalFrame(env, 2) != 0) return;
    (*env)->CallVoidMethod(env, g_host, m.progress, (jlong)current, (jlong)total);
    clear_exception(env, "progress");
    (*env)->PopLocalFrame(env, NULL);
}

static intptr_t cb_write_chunk(size_t ud, int64_t handle, const uint8_t *buf, size_t len) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    if ((*env)->PushLocalFrame(env, 4) != 0) return -1;
    jobject bb = (*env)->NewDirectByteBuffer(env, (void *)buf, (jlong)len);
    intptr_t r = -1;
    if (bb != NULL) {
        jint n = (*env)->CallIntMethod(env, g_host, m.writeChunk, (jlong)handle, bb, (jint)len);
        if (!clear_exception(env, "writeChunk")) r = (intptr_t)n;
    }
    (*env)->PopLocalFrame(env, NULL);
    return r;
}

static intptr_t cb_read_chunk(size_t ud, int64_t handle, uint8_t *buf, size_t len) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    if ((*env)->PushLocalFrame(env, 4) != 0) return -1;
    jobject bb = (*env)->NewDirectByteBuffer(env, (void *)buf, (jlong)len);
    intptr_t r = -1;
    if (bb != NULL) {
        jint n = (*env)->CallIntMethod(env, g_host, m.readChunk, (jlong)handle, bb, (jint)len);
        if (!clear_exception(env, "readChunk")) r = (intptr_t)n;
    }
    (*env)->PopLocalFrame(env, NULL);
    return r;
}

static int64_t cb_open_read(size_t ud, const char *name, uint64_t *out_size) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    if ((*env)->PushLocalFrame(env, 8) != 0) return -1;
    int64_t result = -1;
    jstring js = (*env)->NewStringUTF(env, name);
    if (js != NULL) {
        jlong handle = (*env)->CallLongMethod(env, g_host, m.openRead, js);
        if (!clear_exception(env, "openRead") && handle >= 0) {
            jlong size = (*env)->CallLongMethod(env, g_host, m.fileSize, handle);
            if (!clear_exception(env, "fileSize") && size >= 0) {
                if (out_size) *out_size = (uint64_t)size;
                result = (int64_t)handle;
            } else {
                (*env)->CallIntMethod(env, g_host, m.closeRead, handle);
                clear_exception(env, "closeRead");
            }
        }
    }
    (*env)->PopLocalFrame(env, NULL);
    return result;
}

static int cb_close_read(size_t ud, int64_t handle) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    jint r = (*env)->CallIntMethod(env, g_host, m.closeRead, (jlong)handle);
    if (clear_exception(env, "closeRead")) return -1;
    return (int)r;
}

static int64_t cb_open_write(size_t ud, const char *name) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    if ((*env)->PushLocalFrame(env, 8) != 0) return -1;
    int64_t result = -1;
    jstring js = (*env)->NewStringUTF(env, name);
    if (js != NULL) {
        jlong handle = (*env)->CallLongMethod(env, g_host, m.openWrite, js);
        if (!clear_exception(env, "openWrite") && handle >= 0) result = (int64_t)handle;
    }
    (*env)->PopLocalFrame(env, NULL);
    return result;
}

static int cb_close_write(size_t ud, int64_t handle) {
    (void)ud;
    JNIEnv *env = get_env();
    if (!env || !g_host) return -1;
    jint r = (*env)->CallIntMethod(env, g_host, m.closeWrite, (jlong)handle);
    if (clear_exception(env, "closeWrite")) return -1;
    return (int)r;
}

/* ---- JNI entry points ---- */

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_setCallbacks(
    JNIEnv *env, jobject thiz, jobject host) {
    (void)thiz;
    if (host == NULL) {
        if (g_host != NULL) {
            (*env)->DeleteGlobalRef(env, g_host);
            g_host = NULL;
        }
        return 0;
    }
    if ((*env)->GetJavaVM(env, &g_vm) != JNI_OK || g_vm == NULL) {
        LOGE("GetJavaVM failed");
        return -1;
    }

    jclass cls = (*env)->GetObjectClass(env, host);
    if (cls == NULL) return -1;

    int bad = 0;
    bad |= get_mid(env, cls, "open", "()I", &m.open);
    bad |= get_mid(env, cls, "close", "()I", &m.close);
    bad |= get_mid(env, cls, "readExact", "(Ljava/nio/ByteBuffer;I)I", &m.readExact);
    bad |= get_mid(env, cls, "writeAll", "(Ljava/nio/ByteBuffer;I)I", &m.writeAll);
    bad |= get_mid(env, cls, "flush", "()I", &m.flush);
    bad |= get_mid(env, cls, "setTimeout", "(J)I", &m.setTimeout);
    bad |= get_mid(env, cls, "getTimeout", "()J", &m.getTimeout);
    bad |= get_mid(env, cls, "getConnectionType", "()I", &m.getConnectionType);
    bad |= get_mid(env, cls, "setConnectionType", "(I)I", &m.setConnectionType);
    bad |= get_mid(env, cls, "ctrlOut", "(IIIILjava/nio/ByteBuffer;I)I", &m.ctrlOut);
    bad |= get_mid(env, cls, "ctrlIn", "(IIIILjava/nio/ByteBuffer;I)I", &m.ctrlIn);
    bad |= get_mid(env, cls, "getBaudrate", "()I", &m.getBaudrate);
    bad |= get_mid(env, cls, "getPortName", "()Ljava/lang/String;", &m.getPortName);
    bad |= get_mid(env, cls, "reenumerate", "(II)I", &m.reenumerate);
    bad |= get_mid(env, cls, "progress", "(JJ)V", &m.progress);
    bad |= get_mid(env, cls, "openRead", "(Ljava/lang/String;)J", &m.openRead);
    bad |= get_mid(env, cls, "fileSize", "(J)J", &m.fileSize);
    bad |= get_mid(env, cls, "readChunk", "(JLjava/nio/ByteBuffer;I)I", &m.readChunk);
    bad |= get_mid(env, cls, "closeRead", "(J)I", &m.closeRead);
    bad |= get_mid(env, cls, "openWrite", "(Ljava/lang/String;)J", &m.openWrite);
    bad |= get_mid(env, cls, "writeChunk", "(JLjava/nio/ByteBuffer;I)I", &m.writeChunk);
    bad |= get_mid(env, cls, "closeWrite", "(J)I", &m.closeWrite);
    (*env)->DeleteLocalRef(env, cls);
    if (bad) return -1;

    jclass pcls = (*env)->FindClass(env,
        "io/github/theoar201/liontool/backend/nonroot/PenumbraPartition");
    if (pcls == NULL) {
        clear_exception(env, "FindClass PenumbraPartition");
        return -1;
    }
    g_partition_ctor = (*env)->GetMethodID(env, pcls, "<init>", "(Ljava/lang/String;JJI)V");
    if (g_partition_ctor == NULL) {
        clear_exception(env, "PenumbraPartition.<init>");
        (*env)->DeleteLocalRef(env, pcls);
        return -1;
    }
    if (g_partition_cls != NULL) (*env)->DeleteGlobalRef(env, g_partition_cls);
    g_partition_cls = (jclass)(*env)->NewGlobalRef(env, pcls);
    (*env)->DeleteLocalRef(env, pcls);
    if (g_partition_cls == NULL) return -1;

    if (g_host != NULL) (*env)->DeleteGlobalRef(env, g_host);
    g_host = (*env)->NewGlobalRef(env, host);
    if (g_host == NULL) return -1;

    PortCallbacks cbs;
    memset(&cbs, 0, sizeof(cbs));
    cbs.user_data = 0;
    cbs.open = cb_open;
    cbs.close = cb_close;
    cbs.read_exact = cb_read_exact;
    cbs.write_all = cb_write_all;
    cbs.flush = cb_flush;
    cbs.set_timeout = cb_set_timeout;
    cbs.get_timeout = cb_get_timeout;
    cbs.connection_type = cb_connection_type;
    cbs.set_connection_type = cb_set_connection_type;
    cbs.ctrl_out = cb_ctrl_out;
    cbs.ctrl_in = cb_ctrl_in;
    cbs.get_baudrate = cb_get_baudrate;
    cbs.get_port_name = cb_get_port_name;
    cbs.reenumerate = cb_reenumerate;
    return penumbra_set_port_callbacks(&cbs);
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_connect(
    JNIEnv *env, jobject thiz, jbyteArray da, jbyteArray pl, jbyteArray auth,
    jintArray outInfo) {
    (void)thiz;
    PenumbraDeviceInfo info;
    memset(&info, 0, sizeof(info));
    PenumbraError err;
    memset(&err, 0, sizeof(err));

    uint8_t *da_buf = NULL;
    uint8_t *pl_buf = NULL;
    uint8_t *auth_buf = NULL;
    size_t da_len = 0, pl_len = 0, auth_len = 0;

    if (da != NULL) {
        jsize n = (*env)->GetArrayLength(env, da);
        da_len = (size_t)n;
        if (n > 0) {
            da_buf = malloc(da_len);
            if (da_buf) (*env)->GetByteArrayRegion(env, da, 0, n, (jbyte *)da_buf);
        }
    }
    if (pl != NULL) {
        jsize n = (*env)->GetArrayLength(env, pl);
        pl_len = (size_t)n;
        if (n > 0) {
            pl_buf = malloc(pl_len);
            if (pl_buf) (*env)->GetByteArrayRegion(env, pl, 0, n, (jbyte *)pl_buf);
        }
    }
    if (auth != NULL) {
        jsize n = (*env)->GetArrayLength(env, auth);
        auth_len = (size_t)n;
        if (n > 0) {
            auth_buf = malloc(auth_len);
            if (auth_buf) (*env)->GetByteArrayRegion(env, auth, 0, n, (jbyte *)auth_buf);
        }
    }

    if (clear_exception(env, "connect arrays")) {
        free(da_buf);
        free(pl_buf);
        free(auth_buf);
        return -1;
    }

    int rc = penumbra_connect(da_buf, da_len, pl_buf, pl_len, auth_buf, auth_len,
                              &info, &err);
    free(da_buf);
    free(pl_buf);
    free(auth_buf);

    if (rc == 0) {
        if (outInfo != NULL) {
            jint vals[3];
            vals[0] = (jint)info.hw_code;
            vals[1] = (jint)info.hw_subcode;
            vals[2] = (jint)info.connection_type;
            (*env)->SetIntArrayRegion(env, outInfo, 0, 3, vals);
            clear_exception(env, "SetIntArrayRegion");
        }
    } else {
        store_error(&err);
    }
    return (jint)rc;
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_enterDaMode(
    JNIEnv *env, jobject thiz, jintArray out) {
    (void)thiz;
    PenumbraError err;
    memset(&err, 0, sizeof(err));
    int kind = 0, count = 0;
    int rc = penumbra_enter_da_mode(&kind, &count, &err);
    if (rc == 0) {
        if (out != NULL) {
            jint vals[2];
            vals[0] = (jint)kind;
            vals[1] = (jint)count;
            (*env)->SetIntArrayRegion(env, out, 0, 2, vals);
            clear_exception(env, "SetIntArrayRegion");
        }
    } else {
        store_error(&err);
    }
    return (jint)rc;
}

JNIEXPORT jobjectArray JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_getPartitions(
    JNIEnv *env, jobject thiz) {
    (void)thiz;
    PenumbraPartition *parts = NULL;
    int count = 0;
    PenumbraError err;
    memset(&err, 0, sizeof(err));
    int rc = penumbra_get_partitions(&parts, &count, &err);
    if (rc != 0) {
        store_error(&err);
        return NULL;
    }
    if (count < 0) count = 0;
    jobjectArray arr = (*env)->NewObjectArray(env, (jsize)count, g_partition_cls, NULL);
    if (arr != NULL) {
        for (int i = 0; i < count; i++) {
            jstring jname = (*env)->NewStringUTF(env, parts[i].name ? parts[i].name : "");
            if (jname == NULL) break;
            jobject obj = (*env)->NewObject(env, g_partition_cls, g_partition_ctor,
                                            jname, (jlong)parts[i].address,
                                            (jlong)parts[i].size, (jint)parts[i].kind);
            (*env)->DeleteLocalRef(env, jname);
            if (obj == NULL) break;
            (*env)->SetObjectArrayElement(env, arr, (jsize)i, obj);
            (*env)->DeleteLocalRef(env, obj);
        }
    }
    penumbra_free_partitions(parts, count);
    return arr;
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_readPartition(
    JNIEnv *env, jobject thiz, jstring name, jlong handle) {
    (void)thiz;
    if (name == NULL) return -1;
    const char *cname = (*env)->GetStringUTFChars(env, name, NULL);
    if (cname == NULL) return -1;
    PenumbraError err;
    memset(&err, 0, sizeof(err));
    int rc = penumbra_read_partition(cname, (int64_t)handle, cb_write_chunk, 0,
                                     cb_progress, 0, &err);
    (*env)->ReleaseStringUTFChars(env, name, cname);
    if (rc != 0) store_error(&err);
    return (jint)rc;
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_writePartition(
    JNIEnv *env, jobject thiz, jstring name, jlong size, jlong handle) {
    (void)thiz;
    if (name == NULL) return -1;
    const char *cname = (*env)->GetStringUTFChars(env, name, NULL);
    if (cname == NULL) return -1;
    PenumbraError err;
    memset(&err, 0, sizeof(err));
    int rc = penumbra_write_partition(cname, (uint64_t)size, (int64_t)handle,
                                      cb_read_chunk, 0, cb_progress, 0, &err);
    (*env)->ReleaseStringUTFChars(env, name, cname);
    if (rc != 0) store_error(&err);
    return (jint)rc;
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_erasePartition(
    JNIEnv *env, jobject thiz, jstring name) {
    (void)thiz;
    if (name == NULL) return -1;
    const char *cname = (*env)->GetStringUTFChars(env, name, NULL);
    if (cname == NULL) return -1;
    PenumbraError err;
    memset(&err, 0, sizeof(err));
    int rc = penumbra_erase_partition(cname, cb_progress, 0, &err);
    (*env)->ReleaseStringUTFChars(env, name, cname);
    if (rc != 0) store_error(&err);
    return (jint)rc;
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_flashScatter(
    JNIEnv *env, jobject thiz, jbyteArray scatter) {
    (void)thiz;
    if (scatter == NULL) return -1;
    jsize n = (*env)->GetArrayLength(env, scatter);
    if (n <= 0) return -1;
    uint8_t *buf = malloc((size_t)n);
    if (buf == NULL) return -1;
    (*env)->GetByteArrayRegion(env, scatter, 0, n, (jbyte *)buf);
    if (clear_exception(env, "flashScatter array")) {
        free(buf);
        return -1;
    }
    PenumbraError err;
    memset(&err, 0, sizeof(err));
    int rc = penumbra_flash_scatter(buf, (size_t)n,
                                    cb_open_read, cb_read_chunk, cb_close_read,
                                    cb_open_write, cb_write_chunk, cb_close_write,
                                    0, cb_progress, 0, &err);
    free(buf);
    if (rc != 0) store_error(&err);
    return (jint)rc;
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_reboot(
    JNIEnv *env, jobject thiz, jint mode) {
    (void)thiz;
    (void)env;
    PenumbraError err;
    memset(&err, 0, sizeof(err));
    int rc = penumbra_reboot((int)mode, &err);
    if (rc != 0) store_error(&err);
    return (jint)rc;
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_shutdown(
    JNIEnv *env, jobject thiz) {
    (void)env;
    (void)thiz;
    PenumbraError err;
    memset(&err, 0, sizeof(err));
    int rc = penumbra_shutdown(&err);
    if (rc != 0) store_error(&err);
    return (jint)rc;
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_closeSession(
    JNIEnv *env, jobject thiz) {
    (void)env;
    (void)thiz;
    return (jint)penumbra_close();
}

JNIEXPORT jint JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_reset(
    JNIEnv *env, jobject thiz) {
    (void)thiz;
    int rc = penumbra_reset();
    if (g_host != NULL) {
        (*env)->DeleteGlobalRef(env, g_host);
        g_host = NULL;
    }
    if (g_partition_cls != NULL) {
        (*env)->DeleteGlobalRef(env, (jobject)g_partition_cls);
        g_partition_cls = NULL;
    }
    g_partition_ctor = NULL;
    return (jint)rc;
}

JNIEXPORT jstring JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_lastError(
    JNIEnv *env, jobject thiz) {
    (void)thiz;
    pthread_mutex_lock(&g_err_lock);
    const char *msg = g_last_error ? g_last_error : "";
    jstring js = (*env)->NewStringUTF(env, msg);
    pthread_mutex_unlock(&g_err_lock);
    return js;
}

JNIEXPORT jstring JNICALL
Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_version(
    JNIEnv *env, jobject thiz) {
    (void)thiz;
    const char *v = penumbra_get_version();
    return (*env)->NewStringUTF(env, v ? v : "");
}
