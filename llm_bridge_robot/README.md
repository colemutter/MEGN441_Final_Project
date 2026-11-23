# llm_bridge_robot

Robot side of the LLM bridge. Full setup instructions are in `llm_bridge_computer/README.md`.

```bash
ros2 run llm_bridge_robot llm_client --ros-args -p server_url:=http://<LAPTOP_IP>:8000
```

- Publish questions to `/llm/prompt` (`std_msgs/String`)
- Answers arrive on `/llm/response` (`std_msgs/String`)
