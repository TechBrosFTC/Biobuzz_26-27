package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;


@Autonomous (name = "Aula")
public class Aula extends LinearOpMode{
    @Override
    public void runOpMode() throws InterruptedException {
        //Instancia os motores
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        DcMotorEx leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        DcMotorEx rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        DcMotorEx rightBack = hardwareMap.get(DcMotorEx.class, "rightBack") ;

        //Define o modo dos motores
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //Define a direção dos motores
        shooter.setDirection(DcMotorSimple.Direction.FORWARD); //Define a direção do motor(shooter)
        intake.setDirection(DcMotorSimple.Direction.FORWARD); //Define a direção do motor(intake)
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD); //Define a direção do motor(leftFront)
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD); //Define a direção do motor(leftBack)
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD); //Define a direção do motor(rightFront)
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD); //Define a direção do motor(rightBack)

        //Instancia os Servos da torreta
        CRServo torreta1 = hardwareMap.get(CRServo.class, "torreta") ;
        CRServo torreta2 = hardwareMap.get(CRServo.class, "torreta1") ;

        //Define a direção dos servos da torreta
        torreta1.setDirection(DcMotorSimple.Direction.FORWARD);
        torreta2.setDirection(DcMotorSimple.Direction.REVERSE);

        //Instancia os Servos da rampa da flor
        Servo flor1 = hardwareMap.get(Servo.class, "servoflor");
        Servo flor2 = hardwareMap.get(Servo.class, "servoflor1");

        //Instancia o IMU
        IMU imu  = hardwareMap.get(IMU.class, "imu");

        //Define a orientação do IMU(logo: à direita, USB: para cima)
        RevHubOrientationOnRobot Orientacao = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        ) ;

        //Inicializa o IMU com a orientação definida
        imu.initialize(new IMU.Parameters(Orientacao)) ;

        //Instancia o Pinpoint
        GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        //quantos ticks por milímetro
        odo.setEncoderResolution(76.964, DistanceUnit.MM);
        
        //deslocamento das odometria em relação ao centro do robô
        odo.setOffsets(-55, -120, DistanceUnit.MM); 
        
        //Define as direções das odometrias
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        
        // Inicializa o Pinpoint na Posição Inicial (10, 10, Heading 0)
        odo.initialize();
        odo.setPosition(new Pose2D(INCH, 10.0, 10.0, AngleUnit.DEGREES, 0.0));


        waitForStart(); //Aguarda o início do programa
        
        odo.getPosition().getX(INCH); //Pega a posição em x do robô
        odo.getPosition().getY(INCH); //Pega a posição em y do robô
        odo.getPosition().getHeading(AngleUnit.DEGREES); //Pega a posição em heading do robô(guinada)

        double gyro = imu.getRobotYawPitchRollAngles().getYaw(); //Pega o ângulo da guinada do IMU
        imu.resetYaw(); //Reseta o ângulo da guinada do IMU

        while(opModeIsActive()) {  //Enquanto o programa estiver ativo

            //inicia o movimento dos motores (1 ou -1: mudam o sentido)
            /*
            leftFront.setPower(1);
            leftBack.setPower(1);
            rightFront.setPower(-1);
            rightBack.setPower(-1); */
            
            //Mostra o ângulo da guinada do IMU no telemetry
            /*
            telemetry.addData("gyro", imu.getRobotYawPitchRollAngles().getYaw()); 
            telemetry.update(); */

            //inicia o movimento dos servos continuos(vai de 0.2 a 1; ou -0.2 a -1 para o outro sentido)
            /*
            torreta1.setPower(-1);
            torreta2.setPower(-1); */

        }

        //inicia o movimento dos servos posicionais(é necessario calibrar os servos para as posições desejadas)
        /*
        flor1.setPosition(1);
        flor2.setPosition(1);
        sleep(500);
        flor1.setPosition(1);
        flor2.setPosition(1);
        sleep(500); */

    }
}
