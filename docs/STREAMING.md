# Viewing the robot over WebRTC (Isaac Sim 6.0 on the GCP L4 VM)

## Start / stop
```
sim/demo/stream.sh                    # detects the VM public IP, starts container crawler-stream
docker rm -f crawler-stream      # stop (the VM costs about $0.70/hr while on)
```
Client: Isaac Sim WebRTC Streaming Client (Mac). Server = the IP printed by `stream.sh`, signal port 49100, stream port 47998.
Wait for the renderer first (see "Black screen"); then connect. Status: `docker logs crawler-stream | tail`.

## One-time prerequisites
- Firewall rule (run from a machine with gcloud rights; the VM's own login lacks the scopes). Use your current public IP, not 0.0.0.0/0:
  ```
  gcloud compute firewall-rules create crawler-webrtc-udp --project <your-gcp-project> \
    --direction INGRESS --action ALLOW --rules tcp:8211,tcp:49100,udp:47995-48012,udp:49000-49007 \
    --source-ranges <your public ip>/32
  ```
  If your IP changes: `gcloud compute firewall-rules update crawler-webrtc-udp --source-ranges <new ip>/32`.
- URDF converted to USD at `~/autovolt_out/crawler_v4_usd/` (made by `sim/container/run_in_container.sh sim/demo/load_urdf_check.py`).

## Settings that matter (all already in the scripts)
- `sim/demo/stream_robot.py`: SimulationApp `headless=True`, `extra_args=--/exts/omni.kit.livestream.app/primaryStream/publicIp=<public ip>` (must be a startup arg), then `enable_extension("omni.kit.livestream.app")`.
- Container: `--network=host`, `--entrypoint /isaac-sim/python.sh` (the default entrypoint is runheadless.sh and swallows our script).
- Only `~/docker/isaac-sim/cache/main` is mounted as the cache. Extra cache mounts (ComputeCache, GLCache) gave no speed-up, and one run with them never started the video (cause not confirmed), so they were removed. Every container start still compiles shaders for about 11 minutes.

## Debugging log (2026-10-31): black screen, in the order found
1. **Symptom:** client connects, window stays black. `ss -tn | grep 49100` showed the client connected, so signalling worked.
2. **Shaders compiling.** Log line `Waiting for RtPso async group async compilation: N seconds` for 5-10 min on 4 vCPUs (container ~330% CPU). Not hung. Ready when the log shows `switching to 1x1 layout`:
   `docker exec crawler-stream bash -c 'grep -E "RtPso|1x1 layout" $(find /isaac-sim/kit/logs -name "kit_*.log"|head -1) | tail -1'`
3. **No UDP at all.** `sudo tcpdump -n -i any "udp and not port 53 and not port 123 and not port 68"` while connecting showed nothing in either direction, and `ss -uan` showed no socket on 47998. Cause (a): GCP firewall had no UDP rule for the client's IP; fixed with the rule above. Cause (b): the public IP was set with `set_setting` after startup and the server did not advertise it; fixed by passing it in `extra_args`.
4. **Confirmed working:** tcpdump shows `client.port > vm:47998` and replies both ways, `ss -uan` shows `0.0.0.0:47998`, picture appears.

Quick triage next time: no TCP on 49100 -> firewall tcp or wrong IP in the client; TCP but no UDP -> firewall udp or publicIp; UDP flows but black -> renderer still compiling; GPU/encoder errors -> `docker logs crawler-stream`.

## Unresolved (2026-10-31, later in the session)
After the first working stream, three restarts (see-through car, new camera, extra cache mounts) never produced video: the WebSocket signalling completed, the server announced both peers, then sent no offer and the client retried every ~6 s; no UDP at all. Not resolved. Changes made at that point: transparent car pan/body, closer camera, extra cache mounts (since removed). Next test would be reverting the scene change. Each test costs about 11 minutes of shader compile, so the work moved to lighter tools (see README, "Working locally").

## Known limits
- The VM public IP is ephemeral: it changes on every VM start; `stream.sh` re-detects it, but the client and the firewall source IP may need updating.
- Only one client at a time; the stream does not survive container restarts.
