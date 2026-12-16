#!/bin/bash

# Configuration POST request script
# Usage: ./radio_config.sh [red1_ssid] [red1_key] [red2_ssid] [red2_key] [red3_ssid] [red3_key]

# Default values
RED1_SSID=${1:-"670 Comp Bot"}  # 10.6.70.0/24
RED1_KEY=${2:-"hhsteam670"}
RED2_SSID=${3:-"67 Alpha Bot"}  # 10.0.67.0/24
RED2_KEY=${4:-"hhsteam670"}
RED3_SSID=${5:-"6700 Bot"}      # 10.67.0.0/24
RED3_KEY=${6:-"hhsteam670"}

# IP addresses to try
IPS=("10.6.70.4" "10.0.67.4" "10.67.0.4" "192.168.69.1")

for IP in "${IPS[@]}"; do
  echo "Attempting to configure via $IP..."
  if curl -s --connect-timeout 2 -XPOST "http://$IP/configuration" \
    -H "Content-Type: application/json" \
    -d "{
      \"channel\": 13,
      \"channelBandwidth\": \"40MHz\",
      \"redVlans\": \"10_20_30\",
      \"blueVlans\": \"40_50_60\",
      \"stationConfigurations\": {
        \"red1\": {
          \"ssid\": \"$RED1_SSID\",
          \"wpaKey\": \"$RED1_KEY\"
        },
        \"red2\": {
          \"ssid\": \"$RED2_SSID\",
          \"wpaKey\": \"$RED2_KEY\"
        },
        \"red3\": {
          \"ssid\": \"$RED3_SSID\",
          \"wpaKey\": \"$RED3_KEY\"
        }
      }
    }"; then
    echo -e "\nSuccessfully configured via $IP"
    exit 0
  fi
  echo -e "\nFailed to connect to $IP"
done

echo "Error: Could not connect to any of the specified IP addresses."
exit 1
