//Imports
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.BotchedCode.Constants.RobotMap;

import com.revrobotics.CANSparkBase;
import com.revrobotics.CANSparkLowLevel.MotorType;
import com.revrobotics.CANSparkMax;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.SparkLimitSwitch;
import com.revrobotics.SparkLimitSwitch.Type;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class NewSubsystem extends SubsystemBase {
    //Instance variables

    //Motor controllers
    private CANSparkMax motor1;
    private CANSparkMax motor2;
    private boolean goingUp = false;
    private boolean goingDown = false;
    
    //Constructor
    public NewSubsystem() {
        //Go to RobotMap.java, create a public int ID variable, use that as first argument, use motor type as second
        motor1 = new CANSparkMax(RobotMap.TEST_MOTOR_ONE_ID, MotorType.kBrushless);
        motor2 = new CANSparkMax(RobotMap.TEST_MOTOR_TWO_ID, MotorType.kBrushless);

    }

    public Command Up() {
        motor1.set(RobotMap.TEST_MOTOR_ONE_UP_SPEED);
        goingUp = true;
        goingDown = false;
    }

    public Command Down() {
        motor1.set(RobotMap.TEST_MOTOR_ONE_DOWN_SPEED);
        goingUp = false;
        goingDown = true;
    }

    public Command Motor_Two_Up() {
        motor2.set(RobotMap.TEST_MOTOR_TWO_UP_SPEED);
        goingUp = true;
        goingDown = false;
    }

    public Command Motor_Two_Down() {
        motor2.set(RobotMap.TEST_MOTOR_TWO_DOWN_SPEED);
        goingUp = false;
        goingDown = true;
    }

    public void periodic() {
        SmartDashboard.putBoolean("Going Up?", goingUp);
        SmartDashboard.putBoolean("Going Down?", goingDown);
    } 
}
