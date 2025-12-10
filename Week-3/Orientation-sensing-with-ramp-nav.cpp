#include <Arduino.h>
#include <LiquidCrystal.h>
#include <I2Cdev.h>
#include <MPU6050_6Axis_MotionApps20.h>

namespace Pins
{
	namespace MotorDriver
	{
		constexpr int EN_A = 3; // Right side motors
		constexpr int IN_1 = 12;
		constexpr int IN_2 = 13;

		constexpr int EN_B = 11; // Left side motors
		constexpr int IN_3 = 2;
		constexpr int IN_4 = A1;
	}
}

// MPU varuables
MPU6050 mpu;
bool DMPReady = false;
uint8_t devStatus;
uint8_t FIFOBuffer[64];
Quaternion q;
VectorFloat gravity;
float yaw_pitch_roll[3];
constexpr float PITCH_RAMP_ENTER_THRESHOLD = 15;
constexpr float PITCH_RAMP_LEAVE_THRESHOLD = 10;
float ramp_angle = 0;

// LCD variables
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
unsigned long last_lcd_update;

// Speed variables
constexpr int MAX_SPEED = 255;
constexpr int TURN_SPEED = 255;

enum State
{
	INITIAL,
	MOVING_UP,
	STOPPED,
	DOING_360,
	POST_360,
	MOVING_DOWN,
	COMPLETE
} current_state;

// Time tracking variables
unsigned long current_time;
unsigned long timer;
constexpr unsigned long STOP_DURATION = 4000;
constexpr unsigned long DELAY_BEFORE_STOP = 300;
constexpr unsigned long DURATION_FOR_360 = 1400;
constexpr unsigned long DELAY_AFTER_360 = 250;
constexpr unsigned long DELAY_BEFORE_READING_ANGLE = 500;

void read_mpu();
void set_speed(int right_speed, int left_speed);
void move_forward();
void stop_motors();
void do_360();
void go_to_next_state();
void show_completed_message();

void setup()
{
	pinMode(Pins::MotorDriver::EN_A, OUTPUT);
	pinMode(Pins::MotorDriver::EN_B, OUTPUT);
	pinMode(Pins::MotorDriver::IN_1, OUTPUT);
	pinMode(Pins::MotorDriver::IN_2, OUTPUT);
	pinMode(Pins::MotorDriver::IN_3, OUTPUT);
	pinMode(Pins::MotorDriver::IN_4, OUTPUT);

	lcd.begin(16, 2);

	Wire.begin();
	Wire.setClock(400000);

	mpu.initialize();
	if (!mpu.testConnection())
	{
		lcd.print("Connection fail!");
		while (true)
		{
		}
	}

	devStatus = mpu.dmpInitialize();
	mpu.setXGyroOffset(0);
	mpu.setYGyroOffset(0);
	mpu.setZGyroOffset(0);
	mpu.setXAccelOffset(0);
	mpu.setYAccelOffset(0);
	mpu.setZAccelOffset(0);

	if (devStatus == 0)
	{
		mpu.CalibrateAccel(6);
		mpu.CalibrateGyro(6);
		mpu.setDMPEnabled(true);

		DMPReady = true;
	}

	lcd.print("Ready...");
	delay(1000);

	current_state = INITIAL;
	move_forward();

	lcd.clear();
	lcd.print("Go!");
	delay(500);
}

void loop()
{
	if (current_state == COMPLETE)
		return;

	current_time = millis();
	read_mpu();
	float current_pitch = abs(yaw_pitch_roll[1] * 100);

	switch (current_state)
	{
	case INITIAL:
		move_forward();
		if (current_pitch >= PITCH_RAMP_ENTER_THRESHOLD)
			go_to_next_state();
		break;

	case MOVING_UP:
		move_forward();
		if (current_pitch <= PITCH_RAMP_LEAVE_THRESHOLD)
			go_to_next_state();
		else if (current_time - timer >= DELAY_BEFORE_READING_ANGLE && ramp_angle == 0)
			ramp_angle = current_pitch;
		break;

	case STOPPED:
		if (current_time - timer < DELAY_BEFORE_STOP)
		{
			move_forward();
			break;
		}
		stop_motors();
		if (current_time - timer >= DELAY_BEFORE_STOP + STOP_DURATION)
			go_to_next_state();
		break;

	case DOING_360:
		do_360();
		if (current_time - timer >= DURATION_FOR_360)
			go_to_next_state();
		break;

	case POST_360:
		if (current_time - timer < DELAY_AFTER_360)
		{
			stop_motors();
			break;
		}
		move_forward();
		if (current_pitch >= PITCH_RAMP_ENTER_THRESHOLD)
			go_to_next_state();
		break;

	case MOVING_DOWN:
		move_forward();
		if (current_pitch <= PITCH_RAMP_LEAVE_THRESHOLD)
			go_to_next_state();
		break;

	default:
		break;
	}
}

void read_mpu()
{
	if (!DMPReady)
		return;
	if (mpu.dmpGetCurrentFIFOPacket(FIFOBuffer))
	{
		mpu.dmpGetQuaternion(&q, FIFOBuffer);
		mpu.dmpGetGravity(&gravity, &q);
		mpu.dmpGetYawPitchRoll(yaw_pitch_roll, &q, &gravity);
	}
}

void set_speed(int right_speed, int left_speed)
{
	analogWrite(Pins::MotorDriver::EN_A, right_speed);
	analogWrite(Pins::MotorDriver::EN_B, left_speed);
}

void move_forward()
{
	digitalWrite(Pins::MotorDriver::IN_1, HIGH); // right motors turn forwards
	digitalWrite(Pins::MotorDriver::IN_2, LOW);
	digitalWrite(Pins::MotorDriver::IN_3, HIGH); // left motors turn forwards
	digitalWrite(Pins::MotorDriver::IN_4, LOW);
	set_speed(MAX_SPEED, MAX_SPEED);
}

void stop_motors()
{
	digitalWrite(Pins::MotorDriver::IN_1, LOW);
	digitalWrite(Pins::MotorDriver::IN_2, LOW);
	digitalWrite(Pins::MotorDriver::IN_3, LOW);
	digitalWrite(Pins::MotorDriver::IN_4, LOW);
	set_speed(0, 0);
}

void do_360()
{
	digitalWrite(Pins::MotorDriver::IN_1, HIGH); // right motors turn forwards
	digitalWrite(Pins::MotorDriver::IN_2, LOW);
	digitalWrite(Pins::MotorDriver::IN_3, LOW); // left motors turn backwards
	digitalWrite(Pins::MotorDriver::IN_4, HIGH);
	set_speed(TURN_SPEED, TURN_SPEED);
}

void go_to_next_state()
{
	switch (current_state)
	{
	case INITIAL:
		timer = millis();
		current_state = MOVING_UP;
		break;

	case MOVING_UP:
		timer = millis();
		current_state = STOPPED;
		break;

	case STOPPED:
		timer = millis();
		current_state = DOING_360;
		break;

	case DOING_360:
		timer = millis();
		current_state = POST_360;
		break;

	case POST_360:
		current_state = MOVING_DOWN;
		break;

	case MOVING_DOWN:
		current_state = COMPLETE;
		stop_motors();
		show_completed_message();
		break;

	default:
		break;
	}
}

void show_completed_message()
{
	lcd.clear();
	lcd.print("Ramp angle: ");
	lcd.print(ramp_angle);
}
