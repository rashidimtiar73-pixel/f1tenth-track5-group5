#!/usr/bin/env bash
set -e

echo "Installing Unity Hub repository & package..."
wget -qO - https://hub.unity3d.com/linux/keys/public | gpg --dearmor | sudo tee /usr/share/keyrings/Unity_Technologies_ApS.gpg > /dev/null
sudo sh -c 'echo "deb [signed-by=/usr/share/keyrings/Unity_Technologies_ApS.gpg] https://hub.unity3d.com/linux/repos/deb stable main" > /etc/apt/sources.list.d/unityhub.list'
sudo apt update
sudo apt install -y unityhub

echo ""
echo "Unity Hub installed! Launching Unity Hub..."
echo "1) Sign in with a Unity Personal account"
echo "2) Install Unity Editor 2022.3.52f1 (unityhub://2022.3.52f1/1120fcb54228)"
echo "3) Add Project from Disk -> /home/user/AutoDRIVE"
nohup unityhub >/dev/null 2>&1 &
