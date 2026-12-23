# Use this laptop as the MQTT broker (no Raspberry Pi): start mosquitto, then open the GUI on the Wi-Fi IP.
# Close the mosquitto window to stop the broker. No password: use only on your own hotspot.
$ip = (Get-NetIPAddress -AddressFamily IPv4 -InterfaceAlias 'Wi-Fi' -ErrorAction SilentlyContinue | Select-Object -First 1).IPAddress
if (-not $ip) { Write-Host 'Wi-Fi is not connected'; exit 1 }
Start-Process 'C:\Program Files\mosquitto\mosquitto.exe' -ArgumentList '-v','-c',"`"$PSScriptRoot\broker\pjt16.conf`""
Start-Sleep 2
Write-Host "Broker IP (use this for JETANK): $ip"
& "$PSScriptRoot\run_gui_pc.bat" $ip
