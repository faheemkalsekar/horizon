#!/bin/zsh
# Wait for the ESP32-C3 port, then compile + upload the horizon sketch.
cd "$(dirname "$0")/horizon" || exit 1
setopt NULL_GLOB
if [[ ${1:-} == --sync-clock ]]; then
  ports=(/dev/cu.usbmodem*)
  [[ -n ${ports[1]} ]] || { echo "No board found"; exit 1; }
  exec python3 ../tools/sync-clock.py "${ports[1]}"
fi
echo "Waiting for ESP32-C3 (plug in with a data cable, or hold BOOT + tap RESET)..."
for i in {1..600}; do
  ports=(/dev/cu.usbmodem*)
  PORT=${ports[1]}
  [[ -n $PORT ]] && break
  sleep 1
done
[[ -z $PORT ]] && { echo "No board found"; exit 1; }
echo "Found $PORT"
sleep 1
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc . || exit 1
for try in 1 2 3 4 5; do
  for i in {1..120}; do
    ports=(/dev/cu.usbmodem*)
    PORT=${ports[1]}
    [[ -n $PORT ]] && break
    sleep 1
  done
  [[ -z $PORT ]] && { echo "Board disappeared"; exit 1; }
  echo "Upload attempt $try on $PORT"
  arduino-cli upload --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,UploadSpeed=460800 -p "$PORT" . && {
    echo FLASH_OK
    sleep 4
    ports=(/dev/cu.usbmodem*)
    [[ -n ${ports[1]} ]] || { echo "Reconnect the board to sync its clock"; exit 1; }
    exec python3 ../tools/sync-clock.py "${ports[1]}"
  }
  sleep 2
done
echo FLASH_FAILED; exit 1
