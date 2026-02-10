**nav2_free_goal_planner_plugin**

A custom Nav2 global planner plugin that generates paths to free-space goals instead of requiring a strictly valid, obstacle-free target pose.
This is useful when goal poses may lie in unknown, occupied, or partially obstructed areas and need to be relaxed to the nearest reachable free cell.

✨ Features

🚀 Automatically relocates invalid goals to the nearest free-space location

🧭 Fully compatible with Nav2 planner_server

🧩 Plugin-based design using pluginlib

⚙️ Configurable search radius and tolerance

🗺️ Works directly with Nav2 costmaps

🤖 Ideal for real-world navigation where goals are approximate
