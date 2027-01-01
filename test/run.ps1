$ErrorActionPreference = "Stop"
Push-Location (Split-Path $PSScriptRoot -Parent)
try {
  pio run -e s7_esp8266_1m -e s7_esp8266_1m_ota -j 6
  if ($LASTEXITCODE) {throw "PlatformIO build failed"}
  $lib = ".pio/libdeps/s7_esp8266_1m/PubSubClient/src"
  g++ -std=c++17 -O1 -Wall -Wextra -Wno-sign-compare -D_GLIBCXX_ASSERTIONS -DESP8266 -DMQTT_MAX_PACKET_SIZE=2048 -Itest "-I$lib" test/sim.cpp "$lib/PubSubClient.cpp" -o .pio/sim.exe
  if ($LASTEXITCODE) {throw "Native build failed"}
  & .pio/sim.exe
  if ($LASTEXITCODE) {throw "Firmware simulation failed"}
  node test/check.mjs
  if ($LASTEXITCODE) {throw "Browser script, discovery or image validation failed"}
  node test/preview.mjs
  if ($LASTEXITCODE) {throw "Offline preview failed"}
  python -X utf8 -B test/watch_test.py
  if ($LASTEXITCODE) {throw "Soak monitor checks failed"}
} finally { Pop-Location }
