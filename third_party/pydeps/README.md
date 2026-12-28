Python packages this branch needs that the comma 3X system image (AGNOS 13.1) does not include:

- kaitaistruct 0.11 (MIT)        - used by system/ubloxd (GPS)
- flask 3.1.2 (BSD-3-Clause)     - used by system/fleetmanager (web page)
- werkzeug 3.1.3, itsdangerous 2.2.0, click 8.2.1 (BSD-3-Clause), blinker 1.9.0 (MIT) - needed by flask
- jinja2 3.1.6, markupsafe 3.0.2 (BSD-3-Clause) - needed by flask

They are unpacked here unchanged from their PyPI packages (pure Python), with their licence files,
so that nothing has to be downloaded when the device boots. launch_chffrplus.sh adds this folder
to PYTHONPATH only when the system does not already have these packages.
markupsafe comes from its source package, without the optional C speed-up; it then uses its own Python version.
