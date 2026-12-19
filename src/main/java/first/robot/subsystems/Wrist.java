package first.robot.subsystems;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.bus.CAN;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.trajectory.TrapezoidProfile;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.mechanisms.DifferentialMechanism;

import dev.doglog.DogLog;
import first.robot.subsystems.SubsystemConstants.DiffyWristConstants;

public class Wrist extends SubsystemBase{
    private CANBus canBus = new CANBus(CANPort.CAN_S1);
    private MotionMagicVoltage pivotController = new MotionMagicVoltage(0).withSlot(0);
    private PositionVoltage rotationController = new PositionVoltage(0).withSlot(1);

    private TrapezoidProfile rotationProfile = new TrapezoidProfile(
        new TrapezoidProfile.Constraints(10, 10)
    );
    TrapezoidProfile.State rotationSetpoint = new TrapezoidProfile.State();
    TrapezoidProfile.State rotationGoal = new TrapezoidProfile.State();

    private final DifferentialMechanism<TalonFX> diffMech =
        new DifferentialMechanism<TalonFX>(TalonFX::new, DiffyWristConstants.differentialConstants);

    public Command controlMechanism(double pivotPosition, double rotationPosition){
        return Commands.run(() -> {
            rotationGoal = new TrapezoidProfile.State(rotationPosition,0);
            rotationSetpoint = rotationProfile.calculate(0.2, rotationSetpoint, rotationGoal);
            diffMech.setControl(
                pivotController.withPosition(pivotPosition), 
                rotationController.withPosition(rotationSetpoint.position)
                .withPosition(rotationSetpoint.velocity));}, this);
    }

    @Override
    public void periodic(){
        DogLog.log("wrist/pivotAxisPos", diffMech.getAveragePosition().getValueAsDouble());
        DogLog.log("wist/rotationAxisPos", diffMech.getDifferentialPosition().getValueAsDouble());
    }
}