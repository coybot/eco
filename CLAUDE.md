# Ecosystem — Claude working notes

Internal developer notes. **Do not put hostnames, passwords, AWS account IDs, bucket names, or device certificates in this file** — use a private scratchpad for those.

## Test hardware

- Document companion hostname, Tailscale name, and LAN IP in your private notes, not here.
- Prefer SSH keys over password auth for Jetson access.
- Flight controller: document the stable USB path from `/dev/serial/by-id/` on the aircraft, and set that path in `config.yaml` (`serial_port`).

## On-device layout

Install scripts copy `drone/common/*.py` flat into `~/drone-api/` (or your chosen `INSTALL_DIR`). `config.yaml` and `certs/` live next to `daemon.py` and `drone_sdk.py`.

## Cloud vs local control

- **Cloud**: `daemon.py` connects to AWS IoT Core using `certs/` + `iot_endpoint` in `config.yaml`, subscribes to command topics, executes sandboxed Python that calls `drone_sdk`.
- **Local (perception loop)**: `run_prompt.py` runs the Track A perception loop over SSH; it uses the same `config.yaml` defaults for MAVLink when you do not pass `--mav-port` / `--mav-baud`.
- **Local (Ground Control Station)**: `config.yaml`'s `control_plane: gcs` (default `aws`) points `daemon.py` at a GCS server (see `docs/control-plane.md`) instead of AWS IoT Core — same MQTT topics, no AWS account or internet needed. iOS/Android switch control planes from their Settings screen.

`drone_sdk._connect()` resolves the flight controller MAVLink `target_system` / `target_component` the same way as `run_prompt.py` (prefer ArduPilot heartbeats; avoid bogus `sys=0`).

## Safety defaults

- Confirm disarmed and props-off before motor tests.
- Prefer conservative throttle and duration for ESC checks.
- Always use a stable serial by-id path, not a reorder-sensitive `/dev/ttyACM*`.

## Deployment

The cloud service is not in this repo. Mobile has no deploy step unless the app itself changed.

### Drone on-device (`daemon.py`, `drone_sdk.py`, or any `drone/common/*.py`)

Files are installed flat into `~/drone-api/` on the companion computer. Copy changed files and restart the service:

```bash
DRONE=coybot@quadcopter   # or your host/IP

sshpass -p "$DRONE_SSH_PASSWORD" scp \
  -o PreferredAuthentications=password \
  -o PubkeyAuthentication=no \
  -o StrictHostKeyChecking=accept-new \
  eco/drone/common/daemon.py \
  eco/drone/common/drone_sdk.py \
  eco/drone/common/command_id.py \
  "$DRONE":~/drone-api/

sshpass -p "$DRONE_SSH_PASSWORD" ssh \
  -o PreferredAuthentications=password \
  -o PubkeyAuthentication=no \
  -o StrictHostKeyChecking=accept-new \
  "$DRONE" 'sudo systemctl restart drone-api'
```

**Copy every module the changed file imports, not just the changed file.** `daemon.py`
imports `provisioning`, `wifi_manager` and `command_id` at module scope, so shipping
`daemon.py` alone after adding an import crashes the service on restart with an
`ImportError` that looks nothing like the change you made. If in doubt, copy all of
`drone/common/*.py`.

See the root `CLAUDE.md` for the full SSH options (password-only, `StrictHostKeyChecking`).

### Adding a new SDK function

1. Add it to `drone/common/drone_sdk.py`
2. Add it to the cloud planner's system prompt (cloud service, not in this repo)
3. Deploy the drone code, then the cloud

### Safety gate (`daemon.py` blocked patterns)

`daemon.py` regex-blocks LLM-generated code containing `\bdisarm\s*(` — use `safe_disarm()` for ground disarm or `land()` for in-flight. If you add a new safe wrapper that contains a blocked keyword, verify the regex won't match it (word-boundary `\b` respects `_`).

## Tooling

- Prefer `uv` for Python environments where applicable (see team conventions).

