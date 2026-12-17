#pragma once
// Bump on every release (x.y.z, numbers only). A remote OTA installs only a signed image
// with a strictly newer version (services/ota.h); the USB console may force same/older.
// tools/fw_sign.py reads these three values and checks they are inside the built image.
#define FW_NAME     "fleet-tracker"
#define FW_VERSION  "1.1.29"
#define HW_REVISION "Nabil-V0.3"
// Which framework build made this image (console `status`, boot log): "idf" = Arduino as an
// ESP-IDF 4.4.7 component (env:fleet_tracker_idf, sdkconfig.defaults), "arduino" = Arduino's
// prebuilt libraries (env:fleet_tracker).
#ifdef FW_IDF_BUILD
#define FW_BUILD "idf"
#else
#define FW_BUILD "arduino"
#endif
