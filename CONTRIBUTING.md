# Contributing

Thank you for your interest in Kin2ROS-gen. Bug reports, new wheel configurations, controllers and
documentation fixes are welcome.

## Reporting a problem

Open an issue and include:

* the configuration file (or the name of one in `configs/`);
* the command you ran and its complete output;
* for a problem in simulation: ROS 2 distribution, versions of `ros2_controllers` and Navigation2,
  and the log of `navigation.launch.py` (`... 2>&1 | tee nav.log`);
* what you expected to happen.

A generation problem can usually be reproduced without ROS:

```bash
python -m kin2ros_generator.cli <your-config>.yaml -o out --validate
```

## Proposing a change

1. Fork the repository and create a branch from `main`.
2. Set up the environment:

   ```bash
   python3 -m venv .venv && source .venv/bin/activate
   pip install -e ".[dev]"
   ```

3. Make the change. The rules of the code base are in
   [docs/Developer_Guide.md](docs/Developer_Guide.md); the two that matter most:
   * a quantity shared by two generated files has one producer and is imported everywhere else;
   * a rule that the output must satisfy gets a static check and a test.
4. Run the checks:

   ```bash
   python -m unittest discover -s tests -v
   python run_all.py out          # every configuration must end in val=6/6
   ```

5. If the change affects the generated packages, say in the pull request which configurations change
   and attach the output of `diff -r` between the packages generated before and after.
6. If the change affects behavior in simulation, state what you ran (build, launch, navigation
   experiment) and on which versions. A change that was not run in simulation is fine, but say so.
7. Open the pull request against `main` and fill in the template.

## Commit messages

Imperative mood, a subject line of up to about 70 characters, and a body that explains what changed
and why.

## License

By contributing you agree that your contribution is licensed under the Apache License 2.0, the
license of this repository.
