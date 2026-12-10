package first.subsystems.Elevator;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;
import org.littletonrobotics.junction.Logger;
import org.team7525.io.PhoenixUtil;
import org.team7525.io.StatusSignalRefresher;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import static first.subsystems.Elevator.ElevatorConstants.SUBSYSTEM_NAME;
import static first.subsystems.Elevator.ElevatorConstants.ElectricalConfiguration.*;
import static first.subsystems.Elevator.ElevatorConstants.ControlsConfiguration.*;
import static first.subsystems.Elevator.ElevatorConstants.MechanicalConfiguration.*;
import static first.GlobalConstants.MAX_CAN_RETRIES;
import static first.GlobalConstants.CAN_TIMEOUT;
import static first.GlobalConstants.CAN_UPDATE_FREQ;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.alerts.AlertableCollection;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import static org.team7525.util.Zeros.*;

public class ElevatorIOReal implements ElevatorIO {
    protected final TalonFX elevatorMotor = new TalonFX(LEADER_CAN_ID, CAN_BUS);
    protected final TalonFX elevatorFollowerMotor = new TalonFX(FOLLOWER_CAN_ID, CAN_BUS);

    // Alertable Collection
    private final AlertableCollection deviceAlerts = new AlertableCollection("Elevator")
        .withAlertable(elevatorMotor)
        .withAlertable(elevatorFollowerMotor);

    // Status Signals
    protected final StatusSignal<Angle> position;
    protected final StatusSignal<AngularVelocity> velocity;
    protected final StatusSignal<Angle> followerPosition;
    protected final StatusSignal<AngularVelocity> followerVelocity;
    protected final StatusSignal<Voltage> appliedVolts;
    protected final StatusSignal<Current> torqueCurrent;
    protected final StatusSignal<Current> supplyCurrent;
    protected final StatusSignal<Temperature> temp;
    protected final StatusSignal<Voltage> followerAppliedVolts;
    protected final StatusSignal<Current> followerTorqueCurrent;
    protected final StatusSignal<Current> followerSupplyCurrent;
    protected final StatusSignal<Temperature> followerTemp;

    // Control Requests
    private final VoltageOut voltageRequest = new VoltageOut(ZERO_VOLTAGE).withUpdateFreqHz(ZERO_FREQUENCY);
    private final MotionMagicVoltage positionVoltageRequest = new MotionMagicVoltage(ZERO_DOUBLE).withUpdateFreqHz(ZERO_FREQUENCY);
    public ElevatorIOReal() {
        // Configure motors
        PhoenixUtil.tryUntilOk(MAX_CAN_RETRIES, () -> elevatorMotor.getConfigurator().apply(LEADER_CONFIG, CAN_TIMEOUT.in(Seconds)));
        PhoenixUtil.tryUntilOk(MAX_CAN_RETRIES, () -> elevatorFollowerMotor.getConfigurator().apply(FOLLOWER_CONFIG, CAN_TIMEOUT.in(Seconds)));
        elevatorFollowerMotor.setControl(new Follower(elevatorMotor.getDeviceID(), MotorAlignmentValue.Aligned));

        position = elevatorMotor.getPosition();
        velocity = elevatorMotor.getVelocity();
        followerPosition = elevatorFollowerMotor.getPosition();
        followerVelocity = elevatorFollowerMotor.getVelocity();
        appliedVolts = elevatorMotor.getMotorVoltage();
        torqueCurrent = elevatorMotor.getTorqueCurrent();
        supplyCurrent = elevatorMotor.getSupplyCurrent();
        temp = elevatorMotor.getDeviceTemp();
        followerAppliedVolts = elevatorFollowerMotor.getMotorVoltage();
        followerTorqueCurrent = elevatorFollowerMotor.getTorqueCurrent();
        followerSupplyCurrent = elevatorFollowerMotor.getSupplyCurrent();
        followerTemp = elevatorFollowerMotor.getDeviceTemp();

        BaseStatusSignal.setUpdateFrequencyForAll(
            CAN_UPDATE_FREQ,
            position,
            velocity,
            followerPosition,
            followerVelocity,
            appliedVolts,
            torqueCurrent,
            supplyCurrent,
            temp,
            followerAppliedVolts,
            followerTorqueCurrent,
            followerSupplyCurrent,
            followerTemp
        );

        voltageRequest.withUpdateFreqHz(ZERO_FREQUENCY);
        positionVoltageRequest.withUpdateFreqHz(ZERO_FREQUENCY);
        ParentDevice.optimizeBusUtilizationForAll(elevatorMotor, elevatorFollowerMotor);

        StatusSignalRefresher.getInstance().addStatusSignals(
            position,
            velocity,
            followerPosition,
            followerVelocity,
            appliedVolts,
            torqueCurrent,
            supplyCurrent,
            temp,
            followerAppliedVolts,
            followerTorqueCurrent,
            followerSupplyCurrent,
            followerTemp
        );
    }

    @Override
    public void updateInputs(ElevatorIOInputsAutoLogged inputs, double dt) {
        inputs.primaryMotorData = new ElevatorIOData(
            elevatorMotor.isConnected(),
            position.getValue().timesConversionFactor(ROTATION_TO_LINEAR_CONVERSION).in(Meters),
            velocity.getValue().timesConversionFactor(ROTATION_TO_LINEAR_VELOCITY_CONVERSION).in(MetersPerSecond),
            appliedVolts.getValue().in(Volts),
            supplyCurrent.getValue().in(Amps),
            torqueCurrent.getValue().in(Amps),
            temp.getValue().in(Celsius));
        inputs.followerMotorData = new ElevatorIOData(
            elevatorFollowerMotor.isConnected(),
            followerPosition.getValue().timesConversionFactor(ROTATION_TO_LINEAR_CONVERSION).in(Meters),
            followerVelocity.getValue().timesConversionFactor(ROTATION_TO_LINEAR_VELOCITY_CONVERSION).in(MetersPerSecond),
            followerAppliedVolts.getValue().in(Volts),
            followerSupplyCurrent.getValue().in(Amps),
            followerTorqueCurrent.getValue().in(Amps),
            followerTemp.getValue().in(Celsius));
    }

    @Override
    public void computeOutputs() {
        deviceAlerts.report();
    }

    @Override
    public void runVoltage(Voltage volts) {
        elevatorMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void stop() {
        elevatorMotor.stopMotor();
    }

    @Override
    public void calibrateZero() {
        elevatorMotor.setControl(voltageRequest.withOutput(-1.2));
    }

    @Override
    public void runPosition(Distance position, Voltage feedforward) {
        double conversion = ROTATION_TO_LINEAR_CONVERSION.in(Meters.per(Rotations));
        Logger.recordOutput(SUBSYSTEM_NAME + "/PositionSetpoint", position.in(Meters));
        elevatorMotor.setControl(positionVoltageRequest.withPosition(position.in(Meters) / conversion).withFeedForward(feedforward).withSlot(0));
    }

    @Override
    public void setPIDAndFF(double kP, double kI, double kD, double kS, double kV, double kA, double kG) {
        PhoenixUtil.tryUntilOk(MAX_CAN_RETRIES, () -> elevatorMotor.getConfigurator().apply(LEADER_CONFIG.withSlot0(new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKV(kV).withKA(kA).withKG(kG)), CAN_TIMEOUT.in(Seconds)));
    }

    @Override
    public void zero() {
        new Thread(
            () -> {
                elevatorMotor.setPosition(ZERO_DOUBLE);
                elevatorFollowerMotor.setPosition(ZERO_DOUBLE);
            }
        ).start();
    }

    @Override
    public void setBrakeMode(boolean enabled) {
        Logger.recordOutput(SUBSYSTEM_NAME + "/BrakeMode", enabled);
        new Thread(
            () -> elevatorMotor.configNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast))
        .start();
    }

    @Override
    public void setMotionMagic(double cruiseVelocity, double acceleration, double jerk) {
        PhoenixUtil.tryUntilOk(MAX_CAN_RETRIES, () -> elevatorMotor.getConfigurator().apply(LEADER_CONFIG.withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(cruiseVelocity).withMotionMagicAcceleration(acceleration).withMotionMagicJerk(jerk))));
    }
}
