import requests
import datetime

# --- CONFIG ---
url = "http://192.168.0.167/api/v2/delete"
token = "YOUR_INFLUX_TOKEN_HERE"
org = "89adf0f8058b8502"          # from your URL
bucket = "IOT"

# The rogue point time (UTC)
start = "2026-04-15T08:05:00Z"
stop  = "2026-04-15T08:05:01Z"

# Predicate to match your topic
predicate = 'topic="home/gh/env/temp/00"'

# --- REQUEST ---
headers = {
    "Authorization": f"Token {token}",
    "Content-Type": "application/json"
}

payload = {
    "start": start,
    "stop": stop,
    "predicate": predicate
}

response = requests.post(
    f"{url}?org={org}&bucket={bucket}",
    headers=headers,
    json=payload
)

print("Status:", response.status_code)
print("Response:", response.text)
