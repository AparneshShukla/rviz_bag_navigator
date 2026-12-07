# Contributing

Thanks for helping improve rviz_bag_navigator!

## Reporting bugs and ideas

Open an issue with:
- your ROS 2 distro and OS,
- what you did, what you expected and what happened,
- if possible, a small bag (or the topics and message types) that shows the problem.

## Pull requests

1. Fork the repo and create a branch from `main`.
2. Build and test on at least one supported distro:
   ```bash
   colcon build --packages-select rviz_bag_navigator
   ```
   then load the panel in RViz and check the feature you changed.
3. Keep changes focused: one fix or feature per PR.
4. Follow the existing style (ROS 2 C++ style, 2-space indent, `snake_case_` members).
5. Update `README.md` if you change behaviour users can see.
6. Make sure CI passes.

By submitting a pull request, you agree that your contribution is licensed under
the Apache License 2.0, the same license as this project (see `LICENSE`).
