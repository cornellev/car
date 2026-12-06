# telem

### 1. Shared-memory writer (on the Pi)

Reads CHUDS CAN-FD telemetry and writes `/dev/shm/sensor_shm` at 200 Hz.

```sh
cmake -S telem/shm -B build/telem-shm -DCMAKE_CXX_COMPILER=g++
cmake --build build/telem-shm -j
./build/telem-shm/write_shm            
./build/telem-shm/write_shm vcan0     
```

Or, from `telem/shm`: `just run`

To check that it's writing:

```sh
python3 telem/shm/read_shm.py formatted
```

### 2. Publisher (on the Pi, Zenoh over Tailscale)

```sh
cd telem/zenoh-telemetry
cp .env.example .env                   # fill in TS_CLIENT_ID / TS_CLIENT_SECRET
docker compose up -d --build           # tailscale + zenoh-router + publisher (ros) + subscriber
```

### 3. Subscriber

On another device on the tailnet:

```sh
docker exec ts-authkey-container tailscale ip -4   # run on the publisher Pi to get its IP

cd telem/zenoh-telemetry
ZENOH_CONNECT=tcp/<pi-tailscale-ip>:7447 \
  docker compose up -d --build tailscale subscriber
docker compose logs -f subscriber
```
