#!/bin/bash

# Tìm thiết bị FTDI dựa vào Vendor ID và Product ID
FTDI_ID="0403:6001"

echo "🔍 Đang tìm thiết bị USB có ID $FTDI_ID..."

# Kiểm tra thiết bị có đang kết nối không
if lsusb | grep -q "$FTDI_ID"; then
    # Tìm thiết bị trong /dev/serial/by-id có chứa FTDI
    DEV_PATH=$(readlink -f /dev/serial/by-id/*FTDI*)

    if [ -n "$DEV_PATH" ]; then
        echo "✅ Thiết bị FTDI được tìm thấy tại: $DEV_PATH"
        echo "🚀 Khởi động Micro XRCE Agent..."
        MicroXRCEAgent serial --dev "$DEV_PATH" -b 921600
    else
        echo "⚠️ Không tìm thấy đường dẫn /dev cho thiết bị FTDI."
    fi
else
    echo "❌ Không phát hiện thiết bị USB với ID $FTDI_ID."
fi