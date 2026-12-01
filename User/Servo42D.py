
import serial
import time
import struct
import math
from typing import Tuple


class Servo42D:
    # constants for size
    SIZE_BYTE = 1
    SIZE_WORD = 2
    SIZE_DWORD = 4
    SIZE_DDWORD = 8
    SIZE_INT = 4
    SIZE_FLOAT = 4

    # constants for OD
    OD_NODEID = 0x000
    OD_STATUS_WORD = 0x001
    OD_COMMAND_WORD = 0x002
    OD_VIN_VOLTAGE = 0x003
    OD_MOTOR_MAXVOLT = 0x004
    OD_MOTOR_VOLT_ID = 0x005
    OD_MOTOR_MAXCURR = 0x006
    OD_MOTOR_MAXVEL = 0x007
    OD_MOTOR_PP = 0x008
    OD_MOTOR_ZERO_ELECT = 0x009
    OD_MOTOR_R = 0x00A
    OD_MOTOR_LD = 0x00B
    OD_MOTOR_LQ = 0x00C
    OD_MOTOR_ENC_PPR = 0x00D
    OD_MOTOR_ENC_DIR = 0x00E
    OD_MOTOR_SETPOINT = 0x00F
    OD_MOTOR_PROFILE_VEL = 0x010
    OD_MOTOR_PROFILE_TACEL = 0x011
    OD_MOTOR_PHASES_POL = 0x012
    OD_MOTOR_POS_PULSES = 0x013
    OD_MOTOR_VEL_RPM = 0x014
    OD_MOTOR_CURRENT_ID_MA = 0x015
    OD_MOTOR_CURRENT_IQ_MA = 0x016
    OD_MOTOR_PHASEA_INVERTED = 0x017
    OD_MOTOR_PHASEB_INVERTED = 0x018
    OD_MOTOR_PHASES_SWAPPED = 0x019
    OD_MOTOR_TIME_LOOP = 0x01A
    OD_MOTOR_PID_POS_KP = 0x01B
    OD_MOTOR_PID_POS_KI = 0x01C
    OD_MOTOR_PID_POS_KD = 0x01D
    OD_MOTOR_PID_POS_FF = 0x01E
    OD_MOTOR_PID_POS_RAMP_LIM = 0X01F
    OD_MOTOR_PID_POS_LIMIT = 0X020
    OD_MOTOR_PID_VEL_KP = 0x021
    OD_MOTOR_PID_VEL_KI = 0x022
    OD_MOTOR_PID_VEL_KD = 0x023
    OD_MOTOR_PID_VEL_FF = 0x024
    OD_MOTOR_PID_VEL_RAMP_LIM = 0X025
    OD_MOTOR_PID_VEL_LIMIT = 0X026
    OD_MOTOR_PID_ID_KP = 0x027
    OD_MOTOR_PID_ID_KI = 0x028
    OD_MOTOR_PID_ID_KD = 0x029
    OD_MOTOR_PID_ID_FF = 0x02A
    OD_MOTOR_PID_ID_RAMP_LIM = 0X02B
    OD_MOTOR_PID_ID_LIMIT = 0X02C
    OD_MOTOR_PID_IQ_KP = 0x02D
    OD_MOTOR_PID_IQ_KI = 0x02E
    OD_MOTOR_PID_IQ_KD = 0x02F
    OD_MOTOR_PID_IQ_FF = 0x030
    OD_MOTOR_PID_IQ_RAMP_LIM = 0X031
    OD_MOTOR_PID_IQ_LIMIT = 0X032
    OD_MOTOR_LPFVEL_ALPHA = 0x033
    OD_MOTOR_LPFID_ALPHA = 0x034
    OD_MOTOR_LPFIQ_ALPHA = 0x035
    OD_MOTOR_CURRENT_WINDOW = 0x036
    OD_MOTOR_VELOCITY_WINDOW = 0x037
    OD_MOTOR_POSITION_WINDOW = 0x038
    OD_MOTOR_OUPUT_1 = 0x039
    OD_MOTOR_OUPUT_2 = 0x03A
    OD_MOTOR_OUPUT_3 = 0x03B
    OD_MOTOR_OUPUT_4 = 0x03C

    # Constants for Commands
    MOT_COMMAND_STOP = 0xFF
    MOT_COMMAND_CLEAR = 0xFE
    MOT_COMMAND_RESET = 0xFD
    MOT_COMMAND_ENABLE = 0xFC
    MOT_COMMAND_DISABLE = 0xFB
    MOT_COMMAND_CURRENT_CONTROL = 0x01
    MOT_COMMAND_VELOCITY_CONTROL = 0x02
    MOT_COMMAND_POSITION_CONTROL = 0x03
    MOT_COMMAND_PROFILE_POSITION_CONTROL = 0x04
    MOT_COMMAND_HOME_CURRENT = 0x05
    MOT_COMMAND_HOME_VELOCITY = 0x06
    MOT_COMMAND_HOME_NOW = 0x07
    MOT_COMMAND_START_PP_MOTION = 0x10
    MOT_COMMAND_ALIGN_CURRENT = 0x20
    MOT_COMMAND_ALIGN_ENCODER = 0x21
    MOT_COMMAND_IDENTIFY = 0x22
    MOT_COMMAND_TUNE_CURRENT = 0x23
    MOT_COMMAND_TUNE_VEL = 0x24
    MOT_COMMAND_TUNE_POS = 0x25
    MOT_COMMAND_CHECK_LOOP = 0x26
    MOT_COMMAND_SAVE_DATA = 0x30
    MOT_COMMAND_RESTORE_DATA = 0x31
    MOT_COMMAND_PARAMS_CHANGED = 0x32

    # Constructor
    def __init__(self, port):
        # Set port data for communication
        self.serialport = serial.Serial()
        self.serialport.port = port
        self.serialport.baudrate = 115200
        self.serialport.bytesize=serial.EIGHTBITS
        self.serialport.parity=serial.PARITY_NONE
        self.serialport.stopbits=serial.STOPBITS_ONE
        self.serialport.timeout = 5
        self.serialport.write_timeout = 5
        self.serialport.open()

    #
    # Low level communication protocol
    #

    # compute CRC of outgoing / incoming message
    def __getCheckCRC8(self, buffer: bytearray, length: int)-> int:
        crc = 0x00
        for i in range(0, length):
            extract = buffer[i]
            for bit in range(0, 8):
                sum = (crc ^ extract) & 0x01
                crc = crc >> 1
                if sum > 0:
                    crc = crc ^ 0x8C
                extract = extract >> 1
        return crc

    # send a message and read the answer
    def __WriteGetAnswer(self, txBuffer: bytearray, length: int) -> Tuple[bytearray, bool]:
        # detect if port is opened
        if self.serialport.isOpen() != True:
            print("Error port not opened\n")
            return (bytearray(length), True)
        # write outgoing command bytes
        self.serialport.write(txBuffer)

        # debug output
        #print("Sending bytes: ----->>")
        #for i in range(0,length):
        #    print(f"Value: {txBuffer[i]:#x}") 

        # get NodeID
        NodeID = txBuffer[0] & 0x1F
        # if NodeID is zero then no answer, just return
        if NodeID == 0:
            return (bytearray(length), False)

        # read answer
        rxBuffer = bytearray(12)
        # error in function
        error = False
        # timeout waiting for byte
        timeOut = 0.0
        # number of bytes received
        rxCnt = 0
        # receive byte to byte
        notfinish = True
        while notfinish:
            # icoming byte in serial
            if self.serialport.in_waiting > 0:
                rxBuffer[rxCnt] = int.from_bytes( self.serialport.read(1), byteorder='big', signed=False )
                rxCnt = rxCnt + 1
            else:
                timeOut = timeOut + 0.1
                time.sleep(0.1)
            # recompute length
            if rxCnt >= 2:
                length = (rxBuffer[1] & 0x0F) + 4
            # waiting too long
            if timeOut > 1:
                print("Serial TimeOut\n")
                print("Bytes received:", rxCnt) 
                notfinish = False
                error = True
            # all byte received
            if rxCnt >= length:
                notfinish = False
                error = False

        # debug
        #print("Receiving bytes: <<------")
        #for i in range(0,length):
        #    print(f"Value: {rxBuffer[i]:#x}") 
        
        # check errors
        if not error:
            # get header
            Header = rxBuffer[0] >> 5
            # error if header is not 0b101
            if Header != 0b101:
                print("Error in header, not 0b101, instead is", Header)
                error = True
            # get CRC8
            if rxBuffer[length-1] != self.__getCheckCRC8(rxBuffer, length-1):
                print("Error in CRC. Incoming is: ", rxBuffer[length-1], "Computed is: ", self.__getCheckCRC8(rxBuffer, length-1))
                error = True
            # Msg Error with ErrorCode
            if rxBuffer[1] == 0xC1:
                print("Received an ErrorCode: ", rxBuffer[3])
                error = True

        return (rxBuffer, error)

    #
    # Read and Write messages
    #

    # Read a mem address
    def ReadMem(self, NodeID, Dir=0, IsFloat=False, IsSigned=False):
        # compute length
        length = 4
        # send bytes
        txBuffer = bytearray(length)
        txBuffer[0] = 0b10100000 | NodeID
        txBuffer[1] = 0xA0
        txBuffer[2] = Dir
        txBuffer[3] = self.__getCheckCRC8(txBuffer, 3)
        # send and recieve
        (rxBuffer, error) = self.__WriteGetAnswer(txBuffer, 4)
        # return values
        in_val = 0
        ErrorCode = 0
        # check if error
        if not error:
            # get incoming size
            Size = rxBuffer[1] & 0x0F
            # output in values 3 to 3+Size
            bits = 0
            for i in range(3, Size+3):
                in_val = in_val | ( rxBuffer[i] << bits )
                bits = bits + 8
            # in_val to float
            if IsFloat:
                in_val = struct.unpack('>f', in_val.to_bytes(4, byteorder='big'))[0]
            else:
                # no float, integer but signed (+/-)
                if IsSigned:
                    bits = 8*Size
                    MaxInt = 2**(bits-1) - 1
                    if in_val > MaxInt:
                        in_val = int(in_val - 2*(MaxInt+1))
        else:
            ErrorCode = rxBuffer[3]

        return (in_val, ErrorCode)

    # write to a mem address
    def WriteMem(self, NodeID, Dir, Value, Size, IsFloat):
        # compute length
        length = Size + 4
        # send bytes
        txBuffer = bytearray(length)
        txBuffer[0] = 0b10100000 | NodeID
        txBuffer[1] = 0xB0 | Size
        txBuffer[2] = Dir
        # send data
        if IsFloat:
            # float to binary int
            Value = struct.unpack('!I', struct.pack('!f', Value))[0]
        # copy binary data
        for i in range(3,Size+3):
            txBuffer[i] = Value & 0xFF
            Value = Value >> 8
        # get CRC16
        txBuffer[Size+3] = self.__getCheckCRC8(txBuffer, Size+3)
        # send and recieve
        (rxBuffer, error) = self.__WriteGetAnswer(txBuffer, Size+4)
        if error:
            ErrorCode = rxBuffer[3]
        else:
            ErrorCode = 0
        # return errorcode
        return ErrorCode

    #
    # Function required in normal operation: get motor status and send a command
    #

    # get the status of motor, read StatusWord
    def GetStatus(self, NodeID):
        # read statusword
        (StatusWord, Error) = self.ReadMem(NodeID, self.OD_STATUS_WORD, False, False)
        if Error:
            print("Error Code: ", Error, " while reading StatusWord")
            return (Error, 0, 0, 0)
        # process data
        IsError = StatusWord & 1
        IsEnabled = (StatusWord >> 1) & 1
        ControlMode = (StatusWord >> 3) & 31
        ControlModeStatus = (StatusWord >> 8) & 31
        # DEBUG: print info
        #print("Error is:", IsError)
        #print("Enabled is:", IsEnabled)
        #print("ControlMode is:", ControlMode)
        #print("ControlMdoe Status is:", ControlModeStatus)
        #  return values
        return (IsError, IsEnabled, ControlMode, ControlModeStatus)

    # send a command: write to "command-word" address
    def SendCommand(self, NodeID, Command):
        # send command, no error checking, only possible error is bad comm
        self.WriteMem(NodeID, self.OD_COMMAND_WORD, Command, self.SIZE_WORD, False)

    #
    # Most used memory address for normal operation
    #

    # read the actual motor position
    def GetPositionPulses(self, NodeID):
        # Readmem, no error checking
        (val, err) = self.ReadMem(NodeID, self.OD_MOTOR_POS_PULSES, False, True)
        return val

    # get the actual motor velocity in RPM
    def GetVelocityRPM(self, NodeID):
        # read motor velocity in RPM, float
        (MotorVel, err) = self.ReadMem(NodeID, self.OD_MOTOR_VEL_RPM, True)
        return MotorVel

    # get the actual motor currents Id and Iq
    def GetCurrents(self, NodeID):
        # read current Id - 0x14
        (Id, err) = self.ReadMem(NodeID, self.OD_MOTOR_CURRENT_ID_MA, True)
        # read current Iq - 0x15
        (Iq, err) = self.ReadMem(NodeID, self.OD_MOTOR_CURRENT_IQ_MA, True)
        return (Id,Iq)

    # write to mem address SETPOINT for changing the controller's target
    def SetSetpoint(self, NodeID, value):
        # write setpoint
        self.WriteMem(NodeID, self.OD_MOTOR_SETPOINT, value, self.SIZE_DDWORD, False)

    # read the controller's target
    def GetSetpoint(self, NodeID):
        # readmen
        (val, err) = self.ReadMem(NodeID, self.OD_MOTOR_SETPOINT, False, True)
        return val
    
    #
    # Most frequently used  commands
    #

    # send the command STOP
    def StopMotor(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_STOP)

    # send the command CLEAR
    def ClearError(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_CLEAR)

    # send the command RESET
    def ResetNode(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_RESET)

    # send the command ENABLE
    def EnableMotor(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_ENABLE)

    # send the command DISABLE
    def DisableMotor(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_DISABLE)

    # save the whole object dictionary to flash
    def SaveFlash(self, NodeID):
        # save dictionary to flash
        self.SendCommand(NodeID, self.MOT_COMMAND_SAVE_DATA)

    #
    # Function for changing the CONTROLLER
    #

    def GetControlMode(self, NodeID):
        # control modes
        Modes = ["CURRENT", "VELOCITY", "POSITION", "PROF. POS.", "HOME+CURRENT", "HOME+VEL", "HOME NOW"]
        # read control mode
        (_, _, ControlMode, _) = self.GetStatus(NodeID)
        return Modes[ControlMode]

    def SetControlMode_Current(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_CURRENT_CONTROL)

    def SetControlMode_Velocity(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_VELOCITY_CONTROL)

    def SetControlMode_Position(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_POSITION_CONTROL)

    def SetControlMode_ProfilePosition(self, NodeID):
        # write controlmode
        self.SendCommand(NodeID, self.MOT_COMMAND_PROFILE_POSITION_CONTROL)

    def SetupProfilePosition(self, NodeID, Position, VelMax, Tacel):
        # set tacel and velmax
        self.WriteMem(NodeID, self.OD_MOTOR_PROFILE_VEL, VelMax, self.SIZE_WORD, False)
        self.WriteMem(NodeID, self.OD_MOTOR_PROFILE_TACEL, Tacel, self.SIZE_WORD, False)
        # set destination
        self.WriteMem(NodeID, self.OD_MOTOR_SETPOINT, Position, self.SIZE_DDWORD, False)

    def StartProfilePosition(self, NodeID):
        # start motion
        self.SendCommand(NodeID, self.MOT_COMMAND_START_PP_MOTION)

    def SetControlMode_HomeCurrent(self, NodeID, SetPoint):
        # write setpoint
        self.WriteMem(NodeID, self.OD_MOTOR_SETPOINT, SetPoint, self.SIZE_DDWORD, False)
        # change control mode
        self.SendCommand(NodeID, self.MOT_COMMAND_HOME_CURRENT)

    def SetControlMode_HomeVelocity(self, NodeID, SetPoint):
        # write setpoint
        self.WriteMem(NodeID, self.OD_MOTOR_SETPOINT, SetPoint, self.SIZE_DDWORD, False)
        # change control mode
        self.SendCommand(NodeID, self.MOT_COMMAND_HOME_VELOCITY)

    def SetControlMode_HomeNow(self, NodeID):
        # change control mode
        self.SendCommand(NodeID, self.MOT_COMMAND_HOME_NOW)

    #
    # Function for debugging or checking values
    #

    # Print the whole Object Dictionary
    def PrintOD(self, nID):
        # read NodeID: uint8
        (NodeID, error) = self.ReadMem(nID, self.OD_NODEID, False, False)
        print("NodeID is:", NodeID)
        # read StatusWord, uint16
        (Status, error) = self.ReadMem(nID, self.OD_STATUS_WORD, False, False)
        print("StatusWord is:", Status)
        # read Motor Voltage, float
        (MVoltage, error) = self.ReadMem(nID, self.OD_VIN_VOLTAGE, True, False)
        print("PCB Voltage is:", MVoltage)
        # read Motor Max Voltage, float
        (MaxVoltage, error) = self.ReadMem(nID, self.OD_MOTOR_MAXVOLT, True, False)
        print("MaxVoltage is:", MaxVoltage)
        # read Voltage Align, float
        (VoltAlign, error) = self.ReadMem(nID, self.OD_MOTOR_VOLT_ID, True, False)
        print("Motor Aling Volt is:", VoltAlign)
        # read Motor Max Current, float
        (MaxCurrent, error) = self.ReadMem(nID, self.OD_MOTOR_MAXCURR, True, False)
        print("MaxCurrent is:", MaxCurrent)
        # read Motor Max Velocity, float
        (MaxVelocity, error) = self.ReadMem(nID, self.OD_MOTOR_MAXVEL, True, False)
        print("MaxVelocity is:", MaxVelocity)
        # read Motor Pole Pairs, uint8
        (MotorPP, error) = self.ReadMem(nID, self.OD_MOTOR_PP, False, False)
        print("MotorPP is:", MotorPP)
        # read Motor Zero Electrical Angle, float
        (MotorZEA, error) = self.ReadMem(nID, self.OD_MOTOR_ZERO_ELECT, True, False)
        print("Zero Electrical is:", MotorZEA)
        # read Motor Resistance, float
        (MotorR, error) = self.ReadMem(nID, self.OD_MOTOR_R, True, False)
        print("Motor R is:", MotorR)
        # read Motor Inductance D, float
        (MotorLd, error) = self.ReadMem(nID, self.OD_MOTOR_LD, True, False)
        print("Motor Ld is:", MotorLd)
        # read Motor Inductance Q, float
        (MotorLq, error) = self.ReadMem(nID, self.OD_MOTOR_LQ, True, False)
        print("Motor Lq is:", MotorLq)
        # read encoder PPR, float
        (EncPPR, error) = self.ReadMem(nID, self.OD_MOTOR_ENC_PPR , True, False)
        print("EncPPR is:", EncPPR)
        # read Encoder dir, int16
        (EncDIR, error) = self.ReadMem(nID, self.OD_MOTOR_ENC_DIR, False, True)
        print("EncDIR is:", EncDIR)
        # read Motor SetPoint, int64
        (SetPoint, error) = self.ReadMem(nID, self.OD_MOTOR_SETPOINT, False, True)
        print("SetPoint is:",SetPoint)
        # read Motor Profile Velocity, uint16
        (MaxVelPP, error) = self.ReadMem(nID, self.OD_MOTOR_PROFILE_VEL, False, False)
        print("PP MaxVel is:", MaxVelPP)
        # read Tacel PP in ms, uint16
        (TacelPP, error) = self.ReadMem(nID, self.OD_MOTOR_PROFILE_TACEL, False, False)
        print("PP Tacel is:", TacelPP)
        print("** Motor Input Runtime **")
        # read motor position in pulses, int64
        (MotorPulses, error) = self.ReadMem(nID, self.OD_MOTOR_POS_PULSES, False, True)
        print("MotorPulses is:", MotorPulses)
        # read motor velocity in RPM, float
        (MotorVel, error) = self.ReadMem(nID, self.OD_MOTOR_VEL_RPM, True, False)
        print("MotorVel is:", MotorVel)
        # read motor current Id in mA, float
        (MotorId, error) = self.ReadMem(nID, self.OD_MOTOR_CURRENT_ID_MA, True, False)
        print("Motor Id is:", MotorId)
        # read motor current Iq in mA, float
        (MotorIq, error) = self.ReadMem(nID, self.OD_MOTOR_CURRENT_IQ_MA, True, False)
        print("Motor Iq is:", MotorIq)
        # read motor Phase A inverted, int16
        (PhaseAInv, error) = self.ReadMem(nID, self.OD_MOTOR_PHASEA_INVERTED, False, True)
        print("PhaseAInv is:", PhaseAInv)
        # read motor Phase B Inverted, int6
        (PhaseBInv, error) = self.ReadMem(nID, self.OD_MOTOR_PHASEB_INVERTED, False, True)
        print("PhaseBInv is:",PhaseBInv)
        # read motor Phases Swapped, int16
        (PhSwapp, error) = self.ReadMem(nID, self.OD_MOTOR_PHASES_SWAPPED, False, True)
        print("PhSwapp Iq is:", PhSwapp)
        print("** Motor Control PID Parameters **")
        # read motor time between loops, float, read only
        (MotorTimeLoop, error) = self.ReadMem(nID, self.OD_MOTOR_TIME_LOOP, True, False)
        print("MotorTimeLoop is:", MotorTimeLoop)

        print("   PID in Position")
        # read motor Position PID Kp, float
        (MotorPIDPosKp, error) = self.ReadMem(nID, self.OD_MOTOR_PID_POS_KP, True, False)
        print("MotorPIDPosKp is:", MotorPIDPosKp)
        # read motor Position PID Ki, float
        (MotorPIDPosKi, error) = self.ReadMem(nID, self.OD_MOTOR_PID_POS_KI, True, False)
        print("MotorPIDPosKi is:", MotorPIDPosKi)
        # read motor Position PID Kd, float
        (MotorPIDPosKd, error) = self.ReadMem(nID, self.OD_MOTOR_PID_POS_KD, True, False)
        print("MotorPIDPosKd is:", MotorPIDPosKd)
        # read motor Position PID ff, float
        (MotorPIDPosff, error) = self.ReadMem(nID, self.OD_MOTOR_PID_POS_FF, True, False)
        print("MotorPIDPosff is:", MotorPIDPosff)
        # read motor Position PID ramp limit, float
        (MotorPIDPosramlimit, error) = self.ReadMem(nID, self.OD_MOTOR_PID_POS_RAMP_LIM, True, False)
        print("MotorPIDPosramlimit is:", MotorPIDPosramlimit)
        # read motor Position PID output limit, float
        (MotorPIDPosLimit, error) = self.ReadMem(nID, self.OD_MOTOR_PID_POS_LIMIT, True, False)
        print("MotorPIDPosLimit is:", MotorPIDPosLimit)

        print("   PID in Velocity")
        # read motor Velocity PID Kp, float
        (MotorPIDVelKp, error) = self.ReadMem(nID, self.OD_MOTOR_PID_VEL_KP, True, False)
        print("MotorPIDVelKp is:", MotorPIDVelKp)
        # read motor Velocity PID Ki, float
        (MotorPIDVelKi, error) = self.ReadMem(nID, self.OD_MOTOR_PID_VEL_KI, True, False)
        print("MotorPIDVelKi is:", MotorPIDVelKi)
        # read motor Velocity PID Kd, float
        (MotorPIDVelKd, error) = self.ReadMem(nID, self.OD_MOTOR_PID_VEL_KD, True, False)
        print("MotorPIDVelKd is:", MotorPIDVelKd)
        # read motor Velocity PID ff, float
        (MotorPIDVelff, error) = self.ReadMem(nID, self.OD_MOTOR_PID_VEL_FF, True, False)
        print("MotorPIDVelff is:", MotorPIDVelff)
        # read motor Velocity PID ramp limit, float
        (MotorPIDVelramlimit, error) = self.ReadMem(nID, self.OD_MOTOR_PID_VEL_RAMP_LIM, True, False)
        print("MotorPIDVelramlimit is:",MotorPIDVelramlimit)
        # read motor Velocity PID output limit, float
        (MotorPIDVelLimit, error) = self.ReadMem(nID, self.OD_MOTOR_PID_VEL_LIMIT, True, False)
        print("MotorPIDVelLimit is:", MotorPIDVelLimit)

        print("   PID in Current Id")
        # read motor Current PID Kp, float
        (MotorPIDCurrIdKp, error) = self.ReadMem(nID, self.OD_MOTOR_PID_ID_KP, True, False)
        print("MotorPIDCurrIdKp is:", MotorPIDCurrIdKp)
        # read motor Current PID Ki, float
        (MotorPIDCurrIdKi, error) = self.ReadMem(nID, self.OD_MOTOR_PID_ID_KI, True, False)
        print("MotorPIDCurrIdKi is:", MotorPIDCurrIdKi)
        # read motor Current PID Kd, float
        (MotorPIDCurrIdKd, error) = self.ReadMem(nID, self.OD_MOTOR_PID_ID_KD, True, False)
        print("MotorPIDCurrIdKd is:", MotorPIDCurrIdKd)
        # read motor Current PID ff, float
        (MotorPIDCurrIdff, error) = self.ReadMem(nID, self.OD_MOTOR_PID_ID_FF, True, False)
        print("MotorPIDCurrIdff is:", MotorPIDCurrIdff)
        # read motor Current PID ramp limit, float
        (MotorPIDCUrrIdramlimit, error) = self.ReadMem(nID, self.OD_MOTOR_PID_ID_RAMP_LIM, True, False)
        print("MotorPIDCUrrIdramlimit is:",MotorPIDCUrrIdramlimit)
        # read motor Current PID output limit, float
        (MotorPIDCurrIdLimit, error) = self.ReadMem(nID, self.OD_MOTOR_PID_ID_LIMIT, True, False)
        print("MotorPIDCurrIdLimit is:", MotorPIDCurrIdLimit)

        print("   PID in Current Iq")
        # read motor Current PID Kp, float
        (MotorPIDCurrIqKp, error) = self.ReadMem(nID, self.OD_MOTOR_PID_IQ_KP, True, False)
        print("MotorPIDCurrIqKp is:", MotorPIDCurrIqKp)
        # read motor Current PID Ki, float
        (MotorPIDCurrIqKi, error) = self.ReadMem(nID, self.OD_MOTOR_PID_IQ_KI, True, False)
        print("MotorPIDCurrIqKi is:", MotorPIDCurrIqKi)
        # read motor Current PID Kd, float
        (MotorPIDCurrIqKd, error) = self.ReadMem(nID, self.OD_MOTOR_PID_IQ_KD, True, False)
        print("MotorPIDCurrIqKd is:", MotorPIDCurrIqKd)
        # read motor Current PID ff, float
        (MotorPIDCurrIqff, error) = self.ReadMem(nID, self.OD_MOTOR_PID_IQ_FF, True, False)
        print("MotorPIDCurrIqff is:", MotorPIDCurrIqff)
        # read motor Current PID ramp limit, float
        (MotorPIDCUrrIqramlimit, error) = self.ReadMem(nID, self.OD_MOTOR_PID_IQ_RAMP_LIM, True, False)
        print("MotorPIDCUrrIqramlimit is:",MotorPIDCUrrIqramlimit)
        # read motor Current PID output limit, float
        (MotorPIDCurrIqLimit, error) = self.ReadMem(nID, self.OD_MOTOR_PID_IQ_LIMIT, True, False)
        print("MotorPIDCurrIqLimit is:", MotorPIDCurrIqLimit)

        print("   Low Pass Filter")
        # read motor Low Pass in Vel, float
        (MotorLPVel, error) = self.ReadMem(nID, self.OD_MOTOR_LPFVEL_ALPHA, True, False)
        print("MotorLPVel is:", MotorLPVel)
        # read motor Low Pass in Id, float
        (MotorLPId, error) = self.ReadMem(nID, self.OD_MOTOR_LPFID_ALPHA, True, False)
        print("MotorLPId is:", MotorLPId)
        # read motor Low Pass in Iq, float
        (MotorLPIq, error) = self.ReadMem(nID, self.OD_MOTOR_LPFIQ_ALPHA, True, False)
        print("MotorLPIq is:", MotorLPIq)
        # 
        print("   Output Function")
        # read motor Low Pass in Iq, float
        (Output1, error) = self.ReadMem(nID, self.OD_MOTOR_OUPUT_1, True, False)
        print("Output1 is:", Output1)
        # read motor Low Pass in Iq, float
        (Output2, error) = self.ReadMem(nID, self.OD_MOTOR_OUPUT_2, True, False)
        print("Output2 is:", Output2)
        # read motor Low Pass in Iq, float
        (Output3, error) = self.ReadMem(nID, self.OD_MOTOR_OUPUT_3, True, False)
        print("Output3 is:", Output3)
        # read motor Low Pass in Iq, float
        (Output4, error) = self.ReadMem(nID, self.OD_MOTOR_OUPUT_4, True, False)
        print("Output4 is:", Output4)

    # function for read the motor output, usually set afer some function
    def ReadFunctionOutput(self, NodeID):
        # read output1
        (Output1, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_1, True, False)
        print("Output1 is:", Output1)
        # read output2
        (Output2, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_2, True, False)
        print("Output2 is:", Output2)
        # read output3
        (Output3, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_3, True, False)
        print("Output3 is:", Output3)
        # read output4
        (Output4, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_4, True, False)
        print("Output4 is:", Output4)

    #
    # Function for configuring the motor for first time
    #

    # fill motor data 
    def SetupMotorParams(self, NodeID, MaxVolt, VoltID, MaxImA, maxVelRPM, PolePairs, Res, Ld, Lq):
        # Set Motor operating Voltage
        self.WriteMem(NodeID, self.OD_MOTOR_MAXVOLT, MaxVolt, self.SIZE_FLOAT, True)
        # volt ID 
        self.WriteMem(NodeID, self.OD_MOTOR_VOLT_ID, VoltID, self.SIZE_FLOAT, True)
        # max current in mA
        self.WriteMem(NodeID, self.OD_MOTOR_MAXCURR, MaxImA, self.SIZE_FLOAT, True)
        # max velocity in RPM
        self.WriteMem(NodeID, self.OD_MOTOR_MAXVEL, maxVelRPM, self.SIZE_FLOAT, True)
        # pole-pairs  
        self.WriteMem(NodeID, self.OD_MOTOR_PP, PolePairs, self.SIZE_BYTE, False)
        # Motor Resistance - R - in Ohm
        self.WriteMem(NodeID, self.OD_MOTOR_R, Res, self.SIZE_FLOAT, True)
        # Motor Inductance Ld in H
        self.WriteMem(NodeID, self.OD_MOTOR_LD, Ld, self.SIZE_FLOAT, True)
        # Motor Inductance Lq in H
        self.WriteMem(NodeID, self.OD_MOTOR_LQ, Lq, self.SIZE_FLOAT, True)

    # align the currents
    def AlingCurrent(self, NodeID):
        # send command align encoder
        self.WriteMem(NodeID, self.OD_COMMAND_WORD, self.MOT_COMMAND_ALIGN_CURRENT, self.SIZE_WORD, False)
        # wati for ending
        finish = False
        while not finish:
            # read statusword
            (Error, Enabled, CM, CMStat) = self.GetStatus(NodeID)
            # Error ?
            if Error == 1:
                print("Error while aligning current")
                print("Errorcode is:", CMStat)
                return
            # Check still running
            if Enabled == 1:
                time.sleep(1)
            else:
                finish = True
        # read output1
        (Output1, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_1, True, False)
        print("PhaseA: phaseA is:", Output1)
        # read output2
        (Output2, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_2, True, False)
        print("PhaseA: phaseB is:", Output2)
        # read output3
        (Output3, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_3, True, False)
        print("PhaseB: phaseA is:", Output3)
        # read output2
        (Output4, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_4, True, False)
        print("PhaseB: phaseB is:", Output4)

    # align encoder, compute pole-pairs and zero electrical angle
    def AlingEncoder(self, NodeID):
        # send command align encoder
        self.WriteMem(NodeID, self.OD_COMMAND_WORD, self.MOT_COMMAND_ALIGN_ENCODER, self.SIZE_WORD, False)
        time.sleep(30)
        # wati for ending
        finish = False
        while not finish:
            # read statusword
            (Error, Enabled, CM, CMStat) = self.GetStatus(NodeID)
            # Error ?
            if Error == 1:
                print("Error while aligning encoder")
                print("Errorcode is:", CMStat)
                return
            # Check still running
            if Enabled == 1:
                time.sleep(1)
            else:
                finish = True
        # read output1
        (Output1, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_1, True, False)
        print("Computed Pole-Pairs is:", Output1)
        # read output2
        (Output2, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_2, True, False)
        print("Computed Electrical Zeero Angle is:", Output2)

    # Compute R, Ld and Lq for modelling the motor
    def IdentifyMotor(self, NodeID):
        # send command Identify Motor
        self.WriteMem(NodeID, self.OD_COMMAND_WORD, self.MOT_COMMAND_IDENTIFY, self.SIZE_WORD, False)
        # wati for ending
        finish = False
        while not finish:
            # read statusword
            (Error, Enabled, CM, CMStat) = self.GetStatus(NodeID)
            # Error ?
            if Error == 1:
                print("Error while Identifying Motor")
                print("Errorcode is:", CMStat)
            # Check still running
            if Enabled == 1:
                time.sleep(1)
            else:
                finish = True
        # read output1
        (Output1, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_1, True, False)
        print("Resistance is:", Output1)
        # read output2
        (Output2, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_2, True, False)
        print("est. zero elect. angle is:", Output2)
        # read output3
        (Output3, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_3, True, False)
        print("Lq (mH) is:", 1000*Output3)
        # read output2
        (Output4, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_4, True, False)
        print("Ld (mH) is:", 1000*Output4)

    # tune current PID 
    def SintonizePIDCurrent(self, NodeID):
        # send command to sintonize PID
        self.WriteMem(NodeID, self.OD_COMMAND_WORD, self.MOT_COMMAND_TUNE_CURRENT, self.SIZE_WORD, False)
        # wait unitl motor disabled
        time.sleep(2)
        # print PID and LPF values
        # read PID current Kp
        (Kp_id, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_ID_KP, True, False)
        print("Kp in direct-current:", Kp_id)
        # read PID current Ki
        (Ki_id, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_ID_KI, True, False)
        print("Ki in direct-current:", Ki_id)
        # read PID current Kd
        (Kd_id, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_ID_KD, True, False)
        print("Kd in direct-current:", Kd_id)
        # read PID current Kp
        (Kp_iq, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_IQ_KP, True, False)
        print("Kp in quad-current:", Kp_iq)
        # read PID current Ki
        (Ki_iq, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_IQ_KI, True, False)
        print("Ki in quad-current:", Ki_iq)
        # read PID current Kd
        (Kd_iq, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_IQ_KD, True, False)
        print("Kd in quad-current:", Kd_iq)

    # tune velocity PID
    def SintonizePIDVelocity(self, NodeID):
        # send command to sintonize PID
        self.WriteMem(NodeID, self.OD_COMMAND_WORD, self.MOT_COMMAND_TUNE_VEL, self.SIZE_WORD, False)
        # wait unitl motor disabled
        time.sleep(4)
        # read PID velocity Kp
        (Kp, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_VEL_KP, True, False)
        print("Kp velocity:", Kp)
        # read PID current Ki
        (Ki, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_VEL_KI, True, False)
        print("Ki velocity:", Ki)
        # read PID current Kd
        (Kd, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_VEL_KD, True, False)
        print("Kd velocity:", Kd)
        # print overrun 
        print("*** FUNCTION OVERRUN ***")
        (Output1, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_1, True, False)
        print("OVERRUN 1 is:", Output1)
        (Output2, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_2, True, False)
        print("OVERRUN 2 is:", Output2)
        (Output3, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_3, True, False)
        print("OVERRUN 3 is:", Output3)
        (Output4, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_4, True, False)
        print("OVERRUN 4 is:", Output4)

    # tune Position PID
    def SintonizePIDPosition(self, NodeID):
        # send command to sintonize PID
        self.WriteMem(NodeID, self.OD_COMMAND_WORD, self.MOT_COMMAND_TUNE_POS, self.SIZE_WORD, False)
        # wait unitl motor disabled
        time.sleep(4)
        # read PID Position Kp
        (Kp, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_POS_KP, True, False)
        print("Kp position:", Kp)
        # read PID Position Ki
        (Ki, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_POS_KI, True, False)
        print("Ki position:", Ki)
        # read PID Position Kd
        (Kd, Error) = self.ReadMem(NodeID, self.OD_MOTOR_PID_POS_KD, True, False)
        print("Kd position:", Kd)
        # print overrun 
        print("*** FUNCTION OVERRUN ***")
        (Output1, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_1, True, False)
        print("OVERRUN 1 is:", Output1)
        (Output2, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_2, True, False)
        print("OVERRUN 2 is:", Output2)
        (Output3, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_3, True, False)
        print("OVERRUN 3 is:", Output3)
        (Output4, Error) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_4, True, False)
        print("OVERRUN 4 is:", Output4)

    def TestLoops(self, NodeID):
        # send command to check how time consume each loop
        self.SendCommand(NodeID, self.MOT_COMMAND_CHECK_LOOP)
        # make "noise" printing OD
        self.PrintOD(NodeID)
        # print results
        # read time in current controller
        (TimeCurrent, err) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_1, True)
        print("Current Loop each :", TimeCurrent, " us")
        # read time in velocity controller
        (TimeVel, err) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_2, True)
        print("Velocity Loop each :", TimeVel, " us")
        # read time in position controller
        (TimePos, err) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_3, True)
        print("Position Loop each :", TimePos, " us")
        # read time in profile position controller
        (TimePPos, err) = self.ReadMem(NodeID, self.OD_MOTOR_OUPUT_4, True)
        print("Prof. Pos. Loop each :", TimePPos, " us")
