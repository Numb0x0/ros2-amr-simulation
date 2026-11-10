# Roadmap: chat box and voice-controlled application

The robot side is already an API: an app only needs the "Client API" table in
`docs/INTERFACES.md`. Nothing below requires changing the robotics code.

## Stage 1 - web bridge (about 1 week)
- Add `rosbridge_server` (WebSocket) or a small FastAPI gateway node that wraps the client API:
  `POST /command` -> `/execute_task`, `GET /state` -> `/robot_state`, WebSocket stream of
  feedback, alerts and HRI events, `POST /estop`.
- Camera: `web_video_server` (MJPEG) for `/detector/debug_image` and `/safety/debug_image`.
- Expose one container port (`docker run -p 8080:8080`): the current container publishes only 6080.

## Stage 2 - chat UI (1-2 weeks)
- Single-page web app: chat pane (commands + state feedback as messages), live camera,
  map with the robot pose and room labels, task history (log `/task_status`), alert banner,
  a large emergency-stop button that calls `/estop` directly, manual jog buttons (`/cmd_vel`,
  disabled while a mission runs).
- Battery and sensor panel: needs a `/battery_state` publisher (hardware) and diagnostics.

## Stage 3 - voice (1 week)
- Speech-to-text on the laptop or Jetson (Whisper small / Vosk, offline) -> text -> the same
  `/execute_task`. Text-to-speech of feedback (`say` on macOS today, Piper on the robot).
- Wake word, and a confirmation step for motion commands heard with low confidence.

## Stage 4 - LLM command understanding (optional)
- Replace `task_parser.parse()` with an LLM that must return the same JSON task schema;
  keep the rule-based parser as the validator and fallback. The executive does not change.
- Multi-step requests ("clear Room B") become a list of the existing tasks.

## Robotics work that should come before the app
1. Dog/cat models (or a custom-trained detector) so the animal scan is tested on more than horses.
2. Hazard watch while driving: the wrist camera looks at the floor in the carry pose; add a fixed forward camera or use the scan pose in corridors.
3. Re-enable the Nav2 collision monitor (scan source still disabled).
4. Arm trajectory cancel on `/estop` (today the base stops at once, an arm motion in progress finishes).
5. Hardware bring-up in the order given in `docs/HARDWARE.md`.
