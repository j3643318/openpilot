Python packages this branch needs that the comma 3 system image (AGNOS 12.8) does not include:

- kaitaistruct 0.11 (MIT)        - used by system/ubloxd (GPS)
- flask 3.1.2 (BSD-3-Clause)     - used by system/fleetmanager (web page)
- werkzeug 3.1.3, itsdangerous 2.2.0, click 8.2.1 (BSD-3-Clause), blinker 1.9.0 (MIT) - needed by flask

They are unpacked here unchanged from their PyPI wheels (pure Python), with their licence files,
so that nothing has to be downloaded when the device boots. launch_chffrplus.sh adds this folder
to PYTHONPATH only when the system does not already have these packages.
jinja2 and markupsafe, which flask also needs, are part of the system image and are not copied here.
