# Zenoh-telemetry

Read host shared-memory telemetry and publish it as JSON over Zenoh and Tailscale.
The live publisher, subscribers, demos, and latency reporter run without ROS.
The optional bag API records shared-memory snapshots as JSON-encoded MCAP files.

## Data interface

| Former ROS topic | Zenoh key | Payload | Publisher rate |
|---|---|---|---|
| `/spi_data` | `spi_data` | UTF-8 JSON, `application/json` | ~50 Hz |
| `/topic` | `topic` | UTF-8 text, `text/plain` (`Hello World: N`) | 2 Hz |

The telemetry payload is exactly the JSON previously stored in `std_msgs/String.data`.
There is no new wrapper: `seq`, `global_ts`, `errcount`, `power`, `steering`,
`rpm_front`, `rpm_back`, `gps`, `motor`, `filtered`, and their nested fields keep
the same names, values, and units. `_t_publish_ns` remains an integer Unix-epoch
publication timestamp in nanoseconds. The shared-memory reader and its binary
layout are unchanged.

Zenoh keys omit the ROS leading slash. Existing ROS/DDS clients need to switch
their subscription to Zenoh; their JSON parsing and sensor processing can stay
largely the same:

```python
# Before, in a ROS subscription callback:
data = json.loads(msg.data)

# Now, in a Zenoh subscription callback:
data = json.loads(sample.payload.to_string())
```

Publications use blocking congestion control over TCP. This is a live stream:
there is no replay, retained last value, or guarantee of delivery during a
connection outage. ROS QoS queue depth, domain IDs, remapping, and simulated ROS
time do not apply. Use separate routers or distinct keys if multiple publishers
need isolated streams.

## Setup

Initialize the pinned sensor-reader submodule, then configure Tailscale:

```bash
git submodule update --init --recursive
cp .env.example .env
```

| Variable | Default | Description |
|---|---|---|
| `TS_CLIENT_ID` | required | Tailscale OAuth client ID |
| `TS_CLIENT_SECRET` | required | Tailscale OAuth client secret |
| `ZENOH_CONNECT` | `tcp/127.0.0.1:7447` | Router endpoint; comma-separated endpoints are also supported |
| `ROSBAG_API_PORT` | `8080` | Bag recording HTTP API port |

Start the host sensor writer as before. It owns `/dev/shm/sensor_shm`; the
publisher only reads it and retries attaching if the writer has not started.
The Python publisher does not require GPIO access or pigpio.

```bash
docker compose up -d --build
docker compose logs -f subscriber
```

The default services are:

- `tailscale`: joins the tailnet using the existing hostname and `tag:ros-device`.
- `zenoh-router`: runs Zenoh 1.9.0 on TCP port 7447 inside the Tailscale network
  namespace, using [config/zenoh-router.json5](config/zenoh-router.json5).
- `ros`: the Zenoh telemetry publisher. The old service name is kept for scripts
  and the legacy bag API's workspace lookup. It mounts the host `/dev/shm`.
- `subscriber`: logs JSON received on `spi_data`, using the same Python image.

The router starts after Tailscale is healthy; the publisher starts after the
router container starts. Clients allow up to 10 seconds to establish the initial
connection, and Compose restarts failed processes. Multicast discovery is
disabled; all clients connect explicitly to the router. Only TCP port 7447 needs
to be reachable through the tailnet for live telemetry. There is no published
Docker host port.

The `ros` service still mounts the workspace for compatibility, but Python code
is installed in the image. Rebuild the image after changing the source.

## Remote subscribers

Find the publisher's Tailscale IP:

```bash
docker exec ts-authkey-container tailscale ip -4
```

On a remote machine with this repo and its own Tailscale credentials in `.env`:

```bash
git submodule update --init --recursive
ZENOH_CONNECT=tcp/<publisher-tailscale-ip>:7447 \
  docker compose up -d --build tailscale subscriber
docker compose logs -f subscriber
```

Starting just `tailscale subscriber` does not start a local router or publisher.
The subscriber doesn't need access to the publisher's shared memory.

A standalone Python client on a machine already connected to Tailscale only
needs `pip install eclipse-zenoh==1.9.0`:

```python
import json
import time
import zenoh

config = zenoh.Config.from_json5(json.dumps({
    "mode": "client",
    "connect": {"endpoints": ["tcp/<publisher-tailscale-ip>:7447"]},
    "scouting": {"multicast": {"enabled": False}},
}))


def on_data(sample):
    if sample.kind == zenoh.SampleKind.PUT:
        data = json.loads(sample.payload.to_string())
        print(data)


try:
    with zenoh.open(config) as session:
        subscriber = session.declare_subscriber("spi_data", on_data)
        while True:
            time.sleep(1)
except KeyboardInterrupt:
    pass
```

See the [official Zenoh Python API documentation](https://zenoh-python.readthedocs.io/)
for other client operations.

## Local development and commands

Use Python 3.10 or newer. `nix develop` optionally supplies Python and virtualenv;
ROS is no longer needed in the default development shell.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e 'src/py_pubsub[test]'
```

Run a local router (or point `ZENOH_CONNECT` at an existing one):

```bash
docker run --rm -p 127.0.0.1:7447:7447 \
  -v "$PWD/config/zenoh-router.json5:/config/zenoh-router.json5:ro" \
  eclipse/zenoh:1.9.0 --config /config/zenoh-router.json5
```

The former `ros2 run py_pubsub <command>` commands are installed directly into
the Python environment:

| Command | Behavior |
|---|---|
| `talker` | Publish shared-memory telemetry on `spi_data` at ~50 Hz |
| `listener` | Log the JSON telemetry stream |
| `publisher_test` | Publish the existing random `sensor1`/`sensor2` JSON at 10 Hz |
| `fake_publisher` | Publish changing, dashboard-shaped telemetry on `spi_data` at ~50 Hz |
| `latency_reporter` | Log `delay_ms` from `_t_publish_ns` |
| `talkerdemo` | Publish `Hello World: N` on `topic` at 2 Hz |
| `listenerdemo` | Log messages from `topic` |

For a hardware-free dashboard stream over Tailscale, configure `.env` as in
Setup, then start the router and a local subscriber on the publisher machine:

```bash
docker compose up -d --build tailscale zenoh-router subscriber
docker compose run --build --rm ros fake_publisher
```

In another terminal on that machine, use `docker compose logs -f subscriber`.
On a remote tailnet machine, set `ZENOH_CONNECT` to the publisher's Tailscale
IP and start just its Tailscale client and subscriber:

```bash
ZENOH_CONNECT=tcp/<publisher-tailscale-ip>:7447 \
  docker compose up -d --build tailscale subscriber
docker compose logs -f subscriber
```

`fake_publisher` emits the same full JSON field structure as `talker`, with
finite changing values and an epoch-nanosecond `_t_publish_ns`; it does not
need the host shared-memory writer. Values are synthetic and are for dashboard
development only, not vehicle control or sensor calibration. Use `publisher_test`
and `listener` instead for a minimal hardware-free transport smoke test; the
two-field `sensor1`/`sensor2` payload is not dashboard telemetry. Clocks must
be synchronized between machines for meaningful one-way latency. All commands
close their Zenoh sessions on SIGINT or SIGTERM.

You can also run commands in the existing Compose image:

```bash
docker compose run --rm ros latency_reporter
```

Tests start an isolated local router and use actual TCP pub/sub, including a
temporary shared-memory sensor block. No Tailscale credentials or hardware are
needed:

```bash
python -m pytest src/py_pubsub/test -q
```

## Bag recording

Start the optional API alongside the telemetry services:

```bash
docker compose --profile bag up -d --build
```

`POST /bag/start` attaches to `/dev/shm/sensor_shm` and starts sampling snapshots
at 50 Hz. Each recording is a JSON-encoded MCAP file in `bags/` in this
directory, with the telemetry payload on the `/spi_data` channel. The output
matches the live publisher's JSON shape, including `_t_publish_ns`.
`POST /bag/stop` finalizes the MCAP file. `GET /bag/status` reports the current
recording state and output file. Starting a recording before the shared-memory
writer is available returns HTTP 503; start the writer first.

The API is available on the configured tailnet at
`http://<device-tailscale-ip>:${ROSBAG_API_PORT:-8080}`. Keep the `bags/` output
local; it is generated recording data.
