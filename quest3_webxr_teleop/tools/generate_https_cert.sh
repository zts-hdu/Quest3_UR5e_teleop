#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 <PC-LAN-IP>"
  exit 2
fi

pc_ip="$1"
output_dir="${HOME}/.quest3_webxr_teleop"
mkdir -p "${output_dir}"

openssl req -x509 -nodes -newkey rsa:2048 -sha256 -days 365 \
  -keyout "${output_dir}/key.pem" \
  -out "${output_dir}/cert.pem" \
  -subj "/CN=${pc_ip}" \
  -addext "subjectAltName=IP:${pc_ip},DNS:localhost"

chmod 600 "${output_dir}/key.pem"
echo "Created:"
echo "  ${output_dir}/cert.pem"
echo "  ${output_dir}/key.pem"
