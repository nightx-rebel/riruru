set -e
cd ~/espblower
PIO=$(command -v pio || echo ~/.platformio/penv/bin/pio)
if [ -f main.ino ]; then
  [ -d src ] && mv src src_backup_$(date +%H%M%S)
  mkdir src
  mv main.ino smd_blower_ui.h src/
fi
[ -f full.bin ] && mv full.bin full.bin.old
ENV=$(sed -n 's/^\[env:\(.*\)\].*/\1/p' platformio.ini | head -1)
$PIO run -e "$ENV" -j 1
B=$PWD/.pio/build/$ENV
A=$(find ~/.platformio/packages/framework-arduinoespressif32*/tools/partitions -name boot_app0.bin | head -1)
$PIO pkg exec -p tool-esptoolpy -- esptool.py --chip esp32 merge_bin -o $PWD/full.bin \
  0x1000 $B/bootloader.bin 0x8000 $B/partitions.bin 0xe000 $A 0x10000 $B/firmware.bin
ls -lh full.bin
echo "=== BUILD OK ==="
