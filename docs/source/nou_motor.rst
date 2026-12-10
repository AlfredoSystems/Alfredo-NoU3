NoU_Motor
==========

.. cpp:class:: NoU_Motor

	Controls the output to one of the motor ports on the NoU3.

	The same code runs on every NoU3. On the NoU3.7 the motors are driven by two on-board motor MCUs with silent 24 kHz PWM; earlier boards use a PCA9685 at about 1.5 kHz. Functions marked **NoU3.7 only** do nothing on earlier boards.

	**Public Functions**

	.. cpp:function:: NoU_Motor(uint8_t motorPort)

		Constructs a new :cpp:class:`NoU_Motor` on the specified port.
		
		:param uint8_t motorPort: The port number of the motor, visible in front of each terminal block on the NoU.
		
		.. TODO: add the pins and PWM channel reserved for each motor port

		**Example usage:**

		::

			NoU_Motor myMotor(1);
			
		Constructs a new motor on motor port 1.
		   
	.. cpp:function:: void set(float output)
	
		Sets the power being applied to the motor and the direction of spin. On a NoU3.7 a positive output makes the terminal marked ``+`` positive. Also ends any closed-loop control started with :cpp:func:`setVelocity` or :cpp:func:`setPosition`.

		:param float output: `-1...1` The percentage of power to apply to the motor. The sign reverses the direction.
		
		**Example usage:**
		
		::
		
			myMotor.set(-0.5);
			
		Sets ``myMotor`` to spin in reverse at half speed.
	
	.. cpp:function:: void setBrakeMode(bool isBrakeMode)

		Chooses what the motor does during the off part of each PWM cycle, and when the output is 0.

		:param bool isBrakeMode: If ``true``, the motor brakes (slow decay): it stops quickly and its speed follows the output closely, even at low outputs. If ``false`` (the default), the motor coasts (fast decay): it spins down freely, and low outputs may not move it at all.

		**Example usage:**

		::

			myMotor.setBrakeMode(true);

		.. seealso::

			`This more technical explanation <DecayModes_>`_ of how the brake (slow decay) and coast (fast decay) modes work.

	.. cpp:function:: void setInverted(bool isInverted)
	
		Sets whether the motor should always spin in the direction opposite of standard. This function is usually meant to be used called just once during setup, not repeatedly during operation. To switch the direction of a motor dynamically, use the :cpp:func:`set` function.
		
		:param bool isInverted: If ``true``, sets the motor to spin in the opposite direction of standard. If ``false``, sets the motor to spin normally.
		
		**Example usage:**
		
		::
		
			myMotor.setInverted(true);
			
		Sets ``myMotor`` to be inverted.
	
	.. cpp:function:: void setMinimumOutput(float minimumOutput)
	
		Sets the minimum power that should be sent to the motor when using the :cpp:func:`set` function. Together with :cpp:func:`setMaximumOutput`, this function allows users to map inputs on the interval (0, 1] to (``minimumOutput``, ``maximumOutput``]. That is, if :cpp:func:`set` was passed an input just above zero, it would be mapped to an output just above ``minimumOutput``, which would be sent to the motor.
		
		:param float minimumOutput: `0...1` The minimum power that should be sent to the motor when using ``set``.
		
		.. note::  For motors in a ``NoU_Drivetrain``, the ``setMinimumOutput`` method of the ``NoU_Drivetrain`` class should be used, not this one.
	
	.. cpp:function:: void setMaximumOutput(float maximumOutput)
	
		Sets the maximum power that should be sent to the motor when using the :cpp:func:`set` function. Together with :cpp:func:`setMinimumOutput`, this function allows users to map inputs on the interval (0, 1] to (``minimumOutput``, ``maximumOutput``]. That is, if ``set`` was passed 1 as an input (i.e. full power), it would be mapped to ``maximumOutput``, which would be sent to the motor.
		
		:param float maximumOutput: `0...1` The maximum power that should be sent to the motor when using ``set``.
		
		.. note::  For motors in a ``NoU_Drivetrain``, the ``setMaximumOutput`` method of the ``NoU_Drivetrain`` class should be used, not this one.
	
	.. cpp:function:: void setExponent(float exponent)
	
		Sets the exponent to apply to inputs to the :cpp:func:`set` function.
		
		:param float exponent: The positive exponent to apply to inputs to :cpp:func:`set`.
		
		.. note::  For motors in a ``NoU_Drivetrain``, the ``setExponent`` method of the ``NoU_Drivetrain`` class should be used, not this one.
	
	.. cpp:function:: void setDeadband(float deadband)
	
		Sets the range of inputs to :cpp:func:`set` that should be mapped to zero.
		
		:param float deadband: `0...1` All inputs to :cpp:func:`set` with a smaller magnitude than this parameter will be mapped to zero.
		
		.. note:: For motors in a ``NoU_Drivetrain``, the ``setDeadband`` method of the ``NoU_Drivetrain`` class should be used, not this one.
	
	.. cpp:function:: void setMotorCurve(float minimumOutput, float maximumOutput, float deadband, float exponent)

		Sets :cpp:func:`setMinimumOutput`, :cpp:func:`setMaximumOutput`, :cpp:func:`setDeadband` and :cpp:func:`setExponent` in one call.

	**Encoders**

	.. cpp:function:: void beginEncoder(int8_t pinA = -1, int8_t pinB = -1)

		Starts reading this motor's encoder. Call it after ``NoU3.begin()``.

		With no arguments it uses the encoder port that belongs to this motor port: every port, 1-8, on a NoU3.7, and ports 2-7 on earlier boards. Pass two ESP32 GPIO numbers to read an encoder wired somewhere else.

		**Example usage:**

		::

			myMotor.beginEncoder();

	.. cpp:function:: int32_t getPosition()

		Gets how far the motor has turned since :cpp:func:`resetPosition` was last called, in encoder counts (four counts per encoder cycle). On a NoU3.7 the position counts up while the motor is given a positive output, and the value is refreshed about 100 times a second.

		:return: The position in encoder counts.

	.. cpp:function:: void resetPosition()

		Makes the current position zero.

	.. cpp:function:: float getVelocity()

		**NoU3.7 only.** Gets how fast the motor is turning, smoothed over about 30 ms. Needs :cpp:func:`beginEncoder`.

		:return: The speed in encoder counts per second. 0 on earlier boards.

	**Current sensing (NoU3.7 only)**

	.. cpp:function:: void beginCurrentSense()

		Makes current readings refresh about 100 times a second instead of 20. Not needed if :cpp:func:`beginEncoder` has been called on any motor on the same side of the board (ports 1-4, or ports 5-8).

	.. cpp:function:: float getCurrent()

		Gets the current through the motor while it is being driven. It rises with load and is highest when the motor is stalled, which makes it useful for detecting that a mechanism has hit something.

		It reads 0 whenever the output is 0, including while the motor brakes to a stop, because the board cannot measure current then.

		:return: The current in amps. 0 on earlier boards.

	.. cpp:function:: void setEncoderInverted(bool isInverted)

		Makes the encoder count the other way. Use it when a positive :cpp:func:`set` makes :cpp:func:`getPosition` go down, which depends on how the motor and its encoder happen to be wired.

		On the NoU3.7 the position does not jump when this changes; it counts the other way from then on. On earlier boards the sign of the position flips, so call it once in ``setup()`` before using the position.

		:param bool isInverted: If ``true``, the encoder counts in the opposite direction.

		**Example usage:**

		::

			myMotor.beginEncoder();
			myMotor.setEncoderInverted(true);

	**Closed-loop control (NoU3.7 only)**

	The NoU3.7's motor MCUs can hold a motor at a speed or drive it to a position by themselves, 1000 times a second, so the control does not depend on how fast ``loop()`` runs. The motor needs an encoder (:cpp:func:`beginEncoder`), and gains must be set first: they start at 0, which does nothing.

	Speeds are in encoder counts per second and positions in encoder counts, the same as :cpp:func:`getPosition`. They always drive in brake mode. Calling :cpp:func:`set` returns the motor to plain output.

	.. important:: Closed-loop control only works when a positive :cpp:func:`set` makes :cpp:func:`getPosition` count **up**. Check that first. If it counts down, call :cpp:func:`setEncoderInverted`. :cpp:func:`setInverted` turns the closed-loop functions around the same way it turns :cpp:func:`set` around, but it does not change the encoder, so an inverted motor usually needs its encoder inverted too.

	If the directions do not match, the control would push the wrong way harder and harder. The motor MCU watches for that: after about a quarter of a second it brakes the motor and :cpp:func:`getControlFault` becomes ``true``.

	Gains depend on the motor and on what it is attached to. See the **NoU3_7_ClosedLoop** example for starting values and how to tune them.

	.. cpp:function:: void setVelocityPID(float kP, float kI, float kF)

		Sets the gains used by :cpp:func:`setVelocity`:

		``output = kF * target + kP * error + kI * (error added up over time)``

		where ``error = target - measured speed`` and ``output`` is on the same -1...1 scale as :cpp:func:`set`.

		:param float kP: Output per count/second of error.
		:param float kI: Output per count/second of error, per second it persists.
		:param float kF: Output per count/second of target. A good first value is 1 divided by the motor's speed at full output.

	.. cpp:function:: void setPositionPID(float kP, float kI, float kD)

		Sets the gains used by :cpp:func:`setPosition`:

		``output = kP * error + kI * (error added up over time) - kD * measured speed``

		where ``error = target - position``.

		:param float kP: Output per count of error.
		:param float kI: Output per count of error, per second it persists.
		:param float kD: Output removed per count/second of speed. Reduces overshoot.

	.. cpp:function:: void setVelocity(float countsPerSecond)

		Holds the motor at a speed. Negative values turn it the other way.

		**Example usage:**

		::

			myMotor.beginEncoder();
			myMotor.setVelocityPID(0.0006, 0.006, 0.00034);
			myMotor.setVelocity(1500);

	.. cpp:function:: void setPosition(int32_t counts)

		Drives the motor to a position and holds it there. There is no speed limit: a far-away target means full output until the motor gets close.

		**Example usage:**

		::

			myMotor.beginEncoder();
			myMotor.setPositionPID(0.008, 0.05, 0.0004);
			myMotor.resetPosition();
			myMotor.setPosition(2000);

	.. cpp:function:: bool getControlFault()

		Tells you the motor MCU stopped this motor because closed-loop control was running away: it was pushing hard one way while the encoder showed the motor going the other way, and not slowing down. The cause is an encoder that counts down for a positive output; fix it with :cpp:func:`setEncoderInverted`.

		While the fault is set the motor is held braked and :cpp:func:`setVelocity` / :cpp:func:`setPosition` do nothing. It clears when you call :cpp:func:`set` for the motor, or change :cpp:func:`setInverted` or :cpp:func:`setEncoderInverted`.

		A mechanism that is overpowered and driven backwards against full output for a quarter of a second trips it as well.

		:return: ``true`` if the motor was stopped. Always ``false`` on earlier boards.

.. _DecayModes: https://www.allaboutcircuits.com/technical-articles/difference-slow-decay-mode-fast-decay-mode-h-bridge-dc-motor-applications/
