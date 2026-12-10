#!/usr/bin/env bash
# Make SPI0 on the 40-pin header (pins 19/21/23/24/26) active at boot.
#
# The SSD carries a Jetson-IO overlay (/boot/jetson-io-hdr40-user-custom.dtbo)
# listed under OVERLAYS, but the replacement board's firmware did not apply
# it (no exp-header-pinmux node in /proc/device-tree, MPU-9250 reads 0x00).
# This merges the overlay into the device tree file itself and points the
# default boot entry at it, so nothing depends on overlay support.
#
#   sudo bash ~/rover-capstone/jetson/enable_spi_header.sh && sudo reboot
set -euo pipefail
[ "$(id -u)" -eq 0 ] || { echo "run with sudo"; exit 1; }

BASE=/boot/dtb/kernel_tegra234-p3768-0000+p3767-0005-nv-super.dtb
DTBO=/boot/jetson-io-hdr40-user-custom.dtbo
OUT=/boot/dtb/rover-hdr40-spi.dtb
CONF=/boot/extlinux/extlinux.conf

fdtoverlay -i "$BASE" -o "$OUT" "$DTBO"
# (no "grep -q" in a pipe: with pipefail, dtc's broken pipe would count as failure)
DTS="$(dtc -I dtb -O dts "$OUT" 2>/dev/null)"
case "$DTS" in *spi1_cs0_pz6*) ;; *) echo "merge failed: no SPI pinmux in $OUT"; exit 1 ;; esac

cp -n "$CONF" "$CONF.before-rover-spi"
# Only the JetsonIO entry (the DEFAULT) changes; "primary" stays as it was.
awk -v out="$OUT" '
  /^LABEL / { inio = ($2 == "JetsonIO") }
  inio && $1 == "FDT" { sub(/FDT .*/, "FDT " out) }
  inio && $1 == "OVERLAYS" { next }
  { print }
' "$CONF" > "$CONF.new"
mv "$CONF.new" "$CONF"
echo "Boot entry now:"
sed -n '/^LABEL JetsonIO/,$p' "$CONF"
echo "Backup: $CONF.before-rover-spi. Reboot to apply."
