#pragma once

#define WIFI_SSID     "your-ssid"
#define WIFI_PASSWORD "your-password"

// HTTP endpoint of the microesp-django ingest service on your LAN.
// Comment out (or leave undefined) to disable network posting.
#define INGEST_URL    "http://192.168.1.50:8000/api/ingest"
