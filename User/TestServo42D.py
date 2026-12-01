from Servo42D import Servo42D
import time

###################################################################################
#
# Examples of how to use the default motor interface
#
###################################################################################

# print Status info
def PrintStatus(MyMotor, NodeID):
    # read status
    (IsError, IsEnabled, ControlMode, ControlModeStatus) = MyMotor.GetStatus(NodeID)
    # print info
    print("Erorr is: ", IsError)
    print("Enabled is: ", IsEnabled)
    print("ControlMode is: ", ControlMode)
    print("ControlMode Status is: ", ControlModeStatus)

# setup motor, sintonize PIDs, save data to flash
def FirstStep(MyMotor, NodeID):
    # Clear errors if any
    MyMotor.ClearError(NodeID)
    # Set motor data: Volt, VoltID, MaxI, MaxVel, Pole-Pairs, R, Ld, Lq
    MyMotor.SetupMotorParams(NodeID, 6.0, 3.0, 2000, 500, 50, 4.4, 0.0023, 0.0022)
    # Align Current
    MyMotor.AlingCurrent(NodeID)
    # Align Encoder and compute zero electrical angle and pole-pairs
    MyMotor.AlingEncoder(NodeID)
    # Identify Motor, compute R, Ld and Lq
    MyMotor.IdentifyMotor(NodeID)
    # in case of error
    MyMotor.ClearError(NodeID)
    # PID Current
    MyMotor.SintonizePIDCurrent(NodeID)
    # PID velocity
    MyMotor.SintonizePIDVelocity(NodeID)
    # PID position
    MyMotor.SintonizePIDPosition(NodeID)
    # Save flash
    MyMotor.SaveFlash(NodeID)
    time.sleep(2)
    # print OD
    MyMotor.PrintOD(NodeID)
    # disable motor
    MyMotor.DisableMotor(NodeID)

# test the PID in current
def TestCurrentController(MyMotor, NodeID, Current):
    # Get Status
    MyMotor.GetStatus(NodeID)
    # Clear Errors
    print("Clear Errors")
    MyMotor.ClearError(NodeID)
    # ControlMode to Current
    print("Set Mode Current")
    MyMotor.SetControlMode_Current(NodeID)
    # clear setpoint
    print("Set Setpoint")
    MyMotor.SetSetpoint(NodeID, 0)
    # enable
    print("Enable Motor")
    MyMotor.EnableMotor(NodeID)
    # actual position
    print("Motor start position is: ", MyMotor.GetPositionPulses(1))
    # move with current
    MyMotor.SetSetpoint(NodeID, Current)
    # print 10 position and currents
    i = 0
    imax = 20
    while (i < imax):
        (Id, Iq) = MyMotor.GetCurrents(NodeID)
        Vel = MyMotor.GetVelocityRPM(NodeID)
        print("Currents, Velocity are: (", Iq*1000.0, ",", Id*1000.0, ",", Vel, ")" )
        i = i + 1
        time.sleep(0.1)
    # actual position
    print("Motor last position is: ", MyMotor.GetPositionPulses(NodeID))
    # stop
    MyMotor.StopMotor(NodeID)
    # disable
    MyMotor.DisableMotor(NodeID)

# test velocity PID
def TestVelocityController(MyMotor, NodeID, Velocity):
    # Clear node
    MyMotor.ClearError(NodeID)
    # clear setpoint
    MyMotor.SetSetpoint(NodeID, 0)
    # ControlMode to Velocity
    MyMotor.SetControlMode_Velocity(NodeID)
    # enable
    MyMotor.EnableMotor(NodeID)
    # actual position
    print("Motor start position is: ", MyMotor.GetPositionPulses(NodeID))
    # move
    MyMotor.SetSetpoint(NodeID, Velocity)
    # print 10 currents and velocities
    i = 0
    imax = 10
    while (i < imax):
        (Id, Iq) = MyMotor.GetCurrents(NodeID)
        Vel = MyMotor.GetVelocityRPM(NodeID)
        print("Currents, Velocity are: (", Iq*1000.0, ",", Id*1000.0, ",", Vel, ")" )
        i = i + 1
        time.sleep(1)
    # actual position
    print("Motor last position is: ", MyMotor.GetPositionPulses(NodeID))
    # stop
    MyMotor.StopMotor(NodeID)
    # disable
    MyMotor.DisableMotor(NodeID)

# test Position PID
def TestPositionController(MyMotor, NodeID, Position):
    # Clear node
    MyMotor.ClearError(NodeID)
    # clear setpoint
    MyMotor.SetSetpoint(NodeID, 0)
    # ControlMode to Position
    MyMotor.SetControlMode_Position(NodeID)
    # enable
    MyMotor.EnableMotor(NodeID)
    # actual position
    print("Motor start position is: ", MyMotor.GetPositionPulses(NodeID))
    # move
    MyMotor.SetSetpoint(NodeID, Position)
    # print position until reaching destination
    finish = False
    imax = 10
    while (not finish):
        pos = MyMotor.GetPositionPulses(NodeID)
        print("Actual position is: ", pos)
        err = Position - pos
        if abs(err) < 100:
            finish = True
        time.sleep(2)
    # actual position
    print("Motor last position is: ", MyMotor.GetPositionPulses(NodeID))
    # stop
    MyMotor.StopMotor(NodeID)
    # disable
    MyMotor.DisableMotor(NodeID)

# test profile position
def TestProfilePosition(MyMotor, NodeID, Position, VelRPM, Tacel):
    # Clear node
    MyMotor.ClearError(NodeID)
    # Disable
    MyMotor.DisableMotor(NodeID)
    # ControlMode to Profile Position
    MyMotor.SetControlMode_ProfilePosition(NodeID)
    # enable
    MyMotor.EnableMotor(NodeID)
    # Set profile position data
    MyMotor.SetupProfilePosition(NodeID, Position, VelRPM, Tacel)
    # start motion
    MyMotor.StartProfilePosition(NodeID)
    # actual position
    PosNow = MyMotor.GetPositionPulses(NodeID)
    print("Motor start position is: ", PosNow )
    print("Motor destination is: ", Position)
    # print position until reaching destination
    finish = False
    while (not finish):
        pos = MyMotor.GetPositionPulses(NodeID)
        vel = MyMotor.GetVelocityRPM(NodeID)
        print("Position is:", pos, " velocity is: ", vel)
        err = Position - pos
        if abs(err) < 1000:
            finish = True
        time.sleep(1)
    # actual position
    print("Motor last position is: ", MyMotor.GetPositionPulses(NodeID))
    # stop
    MyMotor.StopMotor(NodeID)
    # disable
    MyMotor.DisableMotor(NodeID)

# test home using current
def TestHomeCurrent(MyMotor, NodeID, Current):
    # Clear node if errors
    MyMotor.ClearError(NodeID)
    # Enabled if disabled
    MyMotor.EnableMotor(NodeID)
    # ControlMode to Home using Current
    MyMotor.SetControlMode_HomeCurrent(NodeID, Current)

# test home using vel
def TestHomeVelocity(MyMotor, NodeID, Velocity):
    # Clear node if errors
    MyMotor.ClearError(NodeID)
    # Enabled if disabled
    MyMotor.EnableMotor(NodeID)
    # ControlMode to Home using Current
    MyMotor.SetControlMode_HomeVelocity(NodeID, Velocity)

###################################################################################
#
# CALL ONLY ONE FUNCTION AT A TIME
#
###################################################################################

# create an instance, setup the right port name
MyMotor = Servo42D("COM3")

# test functions
#MyMotor.PrintOD(1)
#MyMotor.TestLoops(1)
MyMotor.ClearError(1)
MyMotor.IdentifyMotor(1)

# call each function, one by one
#FirstStep(MyMotor, 1)
#TestCurrentController(MyMotor, 1, 100)
#TestVelocityController(MyMotor, 1, -500)
#TestPositionController(MyMotor, 1, 0)
#TestProfilePosition(MyMotor, 1, 0, 100, 1000)
#TestHomeCurrent(MyMotor, 1, -300)
#TestHomeVelocity(MyMotor, 1, 200)
