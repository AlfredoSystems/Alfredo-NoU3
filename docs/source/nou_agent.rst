NoU_Agent
===============

.. cpp:class:: NoU_Agent

    Handles high level/miscellaneous functions of the NoU3. The library by default provides an object of this class called **NoU3**, The user should never have to create their own :cpp:class:`NoU_Agent` object.`

    **Public Functions**

    .. cpp:function:: begin()

        This function must be called in order for the motor ports to function.

        It also works out which NoU3 it is running on. On a NoU3.7 it starts the two motor MCUs, first programming them if their firmware does not match the version built into this library. That takes about a third of a second and only happens on a new board or after a library update.

    .. cpp:function:: NoU3_Hardware getHardware()

        Gets which kind of NoU3 :cpp:func:`begin` found.

        :return: ``NOU3_HARDWARE_MOTOR_MCU`` for a NoU3.7, ``NOU3_HARDWARE_PCA9685`` for a NoU3.6 or earlier, or ``NOU3_HARDWARE_UNKNOWN`` if no motor hardware answered.

    .. cpp:function:: void stopMotors()

        Sets every motor output to 0 and ends any closed-loop control.

    .. cpp:function:: float getBatteryVoltage()
	
		Gets the Vin voltage supplied to the NoU3. The Vin voltage is divided down with a voltage divider and measured with the internal ADC.
		
		:return: A float representation of the NoU3s Vin voltage.

    .. cpp:function:: float getVersionVoltage()
	
		Gets the version voltage of the NoU3. Each version of the NoU3 has a unique voltage divider that can be measured. The NoU3.7 does not have this divider; use :cpp:func:`getHardware` instead.
		
		:return: A float representation of the NoU3s version voltage.