#pragma once
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* camera.capture command adapter.
   Input JSON (fields optional except cmd):
     {"cmd":"camera.capture","id":"...","resolution":"qvga|cif|vga",
      "quality":12,"warmup_frames":2,"timeout_ms":3000,"save_to_sd":false}
   Output JSON string (malloc'd, caller free()):
     {"id":"...","ok":true,"width":320,"height":240,"bytes":12345,
      "capture_ms":..,"encode_ms":..,"timestamp_ms":..,
      "path":"/home/.../xiaobai-photos/....jpg","sha256":"..."}
   or {"id":"...","ok":false,"error":"PHOTO_UPLOAD_FAIL","detail":"..."}
   v2.11: JPEG binary is POSTed to the photo gateway
   (CONFIG_MUSE_XIAOBAI_PHOTO_URL); result carries saved path only. */
char *xb_command_camera_capture(const char *json_in);

#ifdef __cplusplus
}
#endif
