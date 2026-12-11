# rviz_bag_navigator

An RViz2 panel for working with `ros2 bag play` without a pile of terminals: seek on a timeline, watch many topics at once, and search the bag with colour-coded rules.

## Layout

```
Bag  [folder ........................]  [Browse] [Reset]
[Start player] [Stop player] [x] Loop            Player node [auto-detect]
Player: /rosbag2_player  (paused)
Playback
  [Pause] [◀ Step] [0.10 s] [Step ▶] [-10 s] [+10 s]  Rate [1.00]   Go to [mm:ss]
  ║ red  |   |      |                      |                    ║  ← one lane per search rule
  ║ blue      |  |              |                               ║
  [=====================O=======================================]  03:12.40 / 14:55.00
[ Search | Watch | Latched ]
Status line
```

## Features

**Playback**
- Timeline slider in mm:ss from the bag start, plus **Go to `8:30`**, **-10 s / +10 s** and **Rate**.
- **Play / Pause**, which shows the player's real state.
- **Step ▶** publishes the next message.
- **◀ Step** goes back by the step size (default 0.1 s). rosbag2 cannot play backwards, so it seeks back; when paused, it also publishes one message so the displays update.
- **Player auto-detection.** The panel finds the running `ros2 bag play` node (normally `/rosbag2_player`). Controls are greyed out while no player is running.
- **Start/Stop player** from the panel, or use a player you started yourself (it needs `--clock`).
- **Reset** stops the player and clears the bag, results and timeline. Your rules and watched topics are kept.
- **Wall-clock time.** The button next to the time (`mm:ss`) switches every time in the panel to the real time the message was recorded, in a time zone you pick: **Asia/Kolkata**, UTC, your system zone, or any other. The time label then shows e.g. `14:32:05.12 IST` above `03:12.40 / 14:55.00`, and search hits, Watch times and history headers use it too. **Go to** then takes clock times (`14:32`, `14:32:05.5`, `2026-12-09 14:32:05`); `+8:30` or plain seconds still count from the bag start. Hovering the timeline always shows both. Bags recorded with sim time have no real dates, so they stay in mm:ss.

**Search tab: find where things happen in the bag**
- Add as many **rules** as you like. Each rule has a topic, a **Find** pattern and a **colour**. Rules can use **any message type**, not only strings. Messages are turned into text like `ros2 topic echo` output, and the pattern is matched against that text.
- Pattern syntax (grep-like):
  - `lost` means the message contains "lost".
  - `lost; zone_2` means it contains both (AND).
  - `lost; !recovered` means it contains "lost" but not "recovered" (NOT).
  - Tick **Regex** for regular expressions, for example `data: "(lost|error)"` or `linear:\n\s+x: -`.
  - For OR, add another rule for the same topic (it can use the same colour).
  - An empty pattern matches every message on the topic.
- **Changes** keeps only messages whose content differs from the previous one; timestamps are ignored.
- **Search bag** reads the bag file directly, so it works without a player. Hits show:
  - in the results list, coloured per rule, with the whole message below when you select one;
  - as ticks in that rule's **coloured lane above the timeline**. Click a lane to jump there.
- Double-click a hit or use **Prev / Next hit** to jump (2 s early by default). Untick **On** to hide a rule's hits without searching again.

**Times inside messages**
- In the Readable view, a `sec` / `nanosec` pair that is a real date (such as `header.stamp`) shows that date on its parent line, e.g. `stamp  2026-12-09 14:32:05.123 IST`. Number fields named like `*time*` / `*stamp*` holding seconds, ms, µs or ns since 1970 get it next to the number. Copy still gives the plain number. Durations, sim time and time since boot are left alone.

**Watch tab: see many topics at once**
- Add any number of topics, from the bag or live. Each row shows the bag time of the latest message, its age, the message count, and the value on one line.
- Select a row to see the whole latest message.
- Rows matching an enabled search rule for that topic are highlighted in that rule's colour.

**Latched tab: keep the map and TF after seeks**
- Topics recorded as TRANSIENT_LOCAL (for example `/map`, `/tf_static`) are detected from the bag and ticked automatically; you can tick or untick any topic.
- After every seek the panel re-publishes the last value before the seek target. This works when paused and during fast seeking. On Lyrical and newer, the player's `--repeat-all-transient-local` is used as well.

The panel only uses the standard player services (`seek`, `set_rate`, `toggle_paused`, `play_next`, `is_paused`), so it works with a plain `ros2 bag play`. Rules, watched topics and settings are saved in your `.rviz` config file.

## Supported distros

| Distro | Status |
| --- | --- |
| Humble | Main target |
| Jazzy | Supported |
| Kilted | Built in CI |
| Lyrical | Supported (also uses the player's transient-local repeat) |
| Rolling | CI only, early warning |

## Build

```bash
mkdir -p ~/bagnav_ws/src && cd ~/bagnav_ws/src
git clone https://github.com/AparneshShukla/rviz_bag_navigator.git
cd ~/bagnav_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select rviz_bag_navigator
source install/setup.bash
```

## Use

1. Source your robot's workspace too, so custom message types can be decoded.
2. Start RViz with sim time: `rviz2 --ros-args -p use_sim_time:=true`
3. **Panels → Add New Panel → rviz_bag_navigator/BagNavigator**
4. **Browse** to the bag folder, then **Start player**.

## Limits

- Long arrays are cut in the text: 64 items when searching, 16 in the Watch tab. A search stops at 20,000 hits.
- Latched topics are cached in memory (up to 256 MB in total).
- RViz's own **Reset** button (bottom left) clears RViz displays and TF. It doesn't affect this panel.

## Roadmap

- Exact "previous message" stepping per topic (needs a per-topic time index)
- Plotting numeric fields over the bag
- Export of search hits to CSV

## Contributing

Issues and pull requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

Apache-2.0. See [LICENSE](LICENSE).
