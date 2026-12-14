#pragma once
// Bump on every release (x.y.z, numbers only). A remote OTA installs only a signed image
// with a strictly newer version (services/ota.h); the USB console may force same/older.
// tools/fw_sign.py reads these three values and checks they are inside the built image.
#define FW_NAME     "fleet-tracker"
#define FW_VERSION  "1.1.12"
#define HW_REVISION "Nabil-V0.3"
