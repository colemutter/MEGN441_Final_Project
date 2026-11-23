# LLM bridge (robot ⇄ laptop ⇄ Gemini)

```
robot  --(robot hotspot Wi-Fi, HTTP)-->  laptop  --(phone USB tether)-->  Gemini API
```

- `llm_bridge_robot` (on the robot): publish a question on `/llm/prompt`, get the answer on `/llm/response`.
- `llm_bridge_computer` (on the laptop): receives the question, asks Gemini, sends back the answer.

## 1. API key

Create a Gemini API key at https://aistudio.google.com/apikey (there is a free tier) and paste it into
`/Users/colemutter/ros2-area/gemini.env`. `startDockerMac.sh` loads that file into the container.

## 2. Laptop network

1. Plug in the phone and turn on USB tethering (iPhone: Personal Hotspot; Android: USB tethering).
2. Join the robot's hotspot over Wi-Fi.
3. macOS sends internet traffic over whichever service is listed first, so put the phone first:
   System Settings → Network → `...` menu → Set Service Order → drag the phone (iPhone USB / the Android device) above Wi-Fi.
4. Find your laptop's IP on the robot hotspot: `ipconfig getifaddr en0`
5. If the macOS firewall is on, allow incoming connections for Docker.

## 3. Laptop (inside Docker)

The container needs port 8000 published so the robot can reach it. `startDockerMac.sh` already
has `-p 8000:8000`, but that only applies when the container is first created, so recreate it once
(`docker rm -f ros2-dev`, then run the script; this wipes any apt/pip installs you did inside it).

Then inside the container:

```bash
pip install google-genai
cd /mnt/local/ros2_ws && colcon build --packages-select llm_bridge_computer && source install/setup.bash
ros2 run llm_bridge_computer llm_server
```

Optional parameters: `--ros-args -p model:=gemini-3.5-flash-lite -p port:=8000`

## 4. Robot

Copy the `llm_bridge_robot` folder into the robot's workspace `src/`, then:

```bash
colcon build --packages-select llm_bridge_robot && source install/setup.bash
ros2 run llm_bridge_robot llm_client --ros-args -p server_url:=http://<LAPTOP_IP>:8000
```

Nothing needs to be installed on the robot (it only uses Python's built-in `urllib`).

## 5. Try it (on the robot, second terminal)

```bash
ros2 topic echo /llm/response
ros2 topic pub --once /llm/prompt std_msgs/String "data: 'Say hi in five words'"
```

Quick check from the robot without ROS: `curl -d "hello" http://<LAPTOP_IP>:8000`
