#!/bin/bash
# This script creates a backup of the system's installed packages and configurations.

OUTPUT=backup_sistema_$(date +%Y%m%d).txt

{
echo "===== SISTEMA ====="
uname -a
lsb_release -a 2>/dev/null

echo -e "\n===== PAQUETES APT (MANUALES + VERSION) ====="
apt-mark showmanual | while read pkg; do
  dpkg-query -W -f='${binary:Package} ${Version}\n' "$pkg" 2>/dev/null
done

echo -e "\n===== TODOS LOS PAQUETES APT (FULL) ====="
dpkg-query -W -f='${binary:Package} ${Version}\n'

echo -e "\n===== SNAP ====="
snap list 2>/dev/null

echo -e "\n===== FLATPAK ====="
flatpak list --app --columns=application,version 2>/dev/null

echo -e "\n===== PIP (PYTHON GLOBAL) ====="
pip3 freeze 2>/dev/null

echo -e "\n===== NPM GLOBAL ====="
npm list -g --depth=0 2>/dev/null

echo -e "\n===== EXTENSIONES VSCODE ====="
code --list-extensions --show-versions 2>/dev/null

echo -e "\n===== BINARIOS LOCALES ====="
ls /usr/local/bin 2>/dev/null

echo -e "\n===== APPIMAGES ====="
find /home/$USER -type f -name "*.AppImage" 2>/dev/null

echo -e "\n===== EXTENSIONES CHROME (IDs) ====="
ls ~/.config/google-chrome/Default/Extensions 2>/dev/null

echo -e "\n===== SERVICIOS ACTIVOS ====="
systemctl list-unit-files --state=enabled 2>/dev/null

echo -e "\n===== CRONTAB USUARIO ====="
crontab -l 2>/dev/null

echo -e "\n===== CRONTAB ROOT ====="
sudo crontab -l 2>/dev/null

} > "$OUTPUT"
