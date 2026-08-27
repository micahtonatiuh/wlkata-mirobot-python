wlkata-mirobot-python
=====================

Python SDK for the WLKATA Mirobot, a six-axis desktop robotic arm.

Supports Python 3.9 through 3.14 on Windows, Linux and macOS.

Installation
------------

From PyPI:

.. code:: bash

   pip install wlkata-mirobot-python

From source:

.. code:: bash

   python -m pip install .

On Linux you may need ``sudo``, or membership of the ``dialout`` group so your
user can open the serial port:

.. code:: bash

   sudo usermod -a -G dialout $USER   # log out and back in afterwards

Before you start
----------------

-  Power the arm on and connect it to a USB port.
-  Install the CH340 serial driver.
-  Install this SDK.

Quick start
-----------

.. code:: python

   """Cartesian tool control in point-to-point (P2P) mode."""

   import time

   from wlkata_mirobot import WlkataMirobot

   # Connect. With no portname the SDK probes each serial port looking for the arm.
   arm = WlkataMirobot()

   # Homing establishes the arm's zero position. The controller refuses motion
   # commands until this has been done.
   arm.home()

   print("Moving to point A")
   arm.set_tool_pose(200, 20, 230)
   print(f"Current tool pose in the arm's frame: {arm.pose}")
   time.sleep(1)

   print("Moving to point B")
   arm.set_tool_pose(200, 20, 150)
   print(f"Current tool pose in the arm's frame: {arm.pose}")
   time.sleep(1)

   print("Moving to point C, with an explicit tool orientation")
   arm.set_tool_pose(150, -20, 230, roll=30.0, pitch=0, yaw=45.0)
   print(f"Current tool pose in the arm's frame: {arm.pose}")

Naming the port explicitly instead of probing for it:

.. code:: python

   arm = WlkataMirobot(portname="COM3")          # Windows
   arm = WlkataMirobot(portname="/dev/ttyUSB0")  # Linux

Using the arm as a context manager releases the serial port on the way out,
even if something raises:

.. code:: python

   with WlkataMirobot() as arm:
       arm.home()
       arm.set_joint_angle({1: 90.0, 2: 30.0})

Conventions
-----------

-  Joint angles are in degrees, joints numbered 1-6, plus joint 7 for the
   optional linear rail or conveyor (in millimetres).
-  Cartesian poses are ``(x, y, z)`` in millimetres and
   ``(roll, pitch, yaw)`` in degrees.
-  ``arm.status`` is a cached snapshot. Call ``arm.get_status()`` to refresh
   it before reading ``arm.pose``, ``arm.angle`` or ``arm.state``.
-  Read joint angles by number -- ``arm.angle.joint1`` -- rather than through
   the ``a``/``b``/``c``/``x``/``y``/``z`` fields, which are named after G-code
   axis letters and do not line up with the joint numbers.

Examples
--------

Runnable scripts live in ``example/``, one directory per topic: homing, joint
angles, tool poses, the four interpolation modes, speed, tool types and
offsets, the air pump, the gripper, the linear rail and the conveyor.

Manuals
-------

-  ``doc/python_sdk_manual/`` -- SDK guide with the full API reference and
   worked examples (Chinese).
-  ``doc/product_manuals/`` -- WLKATA's official hardware and G-code manuals
   (Chinese).

Changes in 0.2.0
----------------

-  **Fixed an import failure on Python 3.11 and newer.** ``MirobotStatus``
   used mutable dataclass defaults, which those versions reject, so the
   package could not be imported at all.
-  Fixed the ``joint1``-``joint6`` accessors, which returned the wrong
   joint's angle (they were off by three). ``a1``-``a6`` were always correct.
   If your code worked around the old behaviour, remove that workaround.
-  Fixed ``motion_mode``, which always reported ``True``.
-  Fixed the serial read timeout, which collapsed to zero and made reads
   busy-wait.
-  Fixed ``set_conveyor_range``, ``set_joint_angle`` mutating its argument,
   the ``terminator`` argument of ``send_msg`` being ignored,
   ``reset_configuration`` never accepting file objects, and ``debug``
   setters raising ``AttributeError``.
-  Replaced deprecated ``importlib.resources`` and pyserial calls.
-  Translated the code base and examples to English.
-  Added a test suite that runs against a simulated serial port, so no
   hardware is needed.

License
-------

MIT. See ``LICENSE``.
