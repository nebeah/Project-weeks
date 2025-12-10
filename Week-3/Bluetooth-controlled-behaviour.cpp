#include <Arduino.h>
#include <LiquidCrystal.h>
#include <SoftwareSerial.h>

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

namespace Buttons
{
	namespace Pressed
	{
		constexpr char FORWARD = 'F';
		constexpr char BACKWARD = 'B';
		constexpr char RIGHT = 'R';
		constexpr char LEFT = 'L';
	}

	namespace Released
	{
		constexpr char FORWARD = 'f';
		constexpr char BACKWARD = 'b';
		constexpr char RIGHT = 'r';
		constexpr char LEFT = 'l';
	}

}
char input;

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

constexpr int MAX_SPEED = 255;

enum States
{
	STOPPED,
	MOVING_FORWARDS,
	MOVING_BACKWARDS,
	TURNING_LEFT,
	TURNING_RIGHT,
	SPINNING_LEFT,
	SPINNING_RIGHT
} current_state,
	previous_state;

void set_speed(int right_speed, int left_speed);
void move_forward();
void move_backward();
void turn_right(bool go_backwards);
void turn_left(bool go_backwards);
void spin_right();
void spin_left();
void stop_motors();
void switch_state(States new_state);

void setup()
{
	Serial.begin(9600);
	pinMode(Pins::MotorDriver::EN_A, OUTPUT);
	pinMode(Pins::MotorDriver::EN_B, OUTPUT);
	pinMode(Pins::MotorDriver::IN_1, OUTPUT);
	pinMode(Pins::MotorDriver::IN_2, OUTPUT);
	pinMode(Pins::MotorDriver::IN_3, OUTPUT);
	pinMode(Pins::MotorDriver::IN_4, OUTPUT);
}

void loop()
{
	if (!Serial.available())
		return;

	input = Serial.read();
	lcd.clear();
	lcd.println(input);

	switch (input)
	{
	case Buttons::Pressed::FORWARD:
		if (current_state == SPINNING_LEFT)
			switch_state(TURNING_LEFT);
		else if (current_state == SPINNING_RIGHT)
			switch_state(TURNING_RIGHT);
		else if (current_state == STOPPED)
			switch_state(MOVING_FORWARDS);
		break;

	case Buttons::Pressed::BACKWARD:
		if (current_state == SPINNING_LEFT)
			switch_state(TURNING_LEFT);
		else if (current_state == SPINNING_RIGHT)
			switch_state(TURNING_RIGHT);
		else if (current_state == STOPPED)
			switch_state(MOVING_BACKWARDS);
		break;

	case Buttons::Pressed::RIGHT:
		if (current_state == MOVING_FORWARDS || current_state == MOVING_BACKWARDS)
			switch_state(TURNING_RIGHT);
		else if (current_state == STOPPED)
			switch_state(SPINNING_RIGHT);
		break;

	case Buttons::Pressed::LEFT:
		if (current_state == MOVING_FORWARDS || current_state == MOVING_BACKWARDS)
			switch_state(TURNING_LEFT);
		else if (current_state == STOPPED)
			switch_state(SPINNING_LEFT);
		break;

	case Buttons::Released::FORWARD:
		if (current_state == TURNING_RIGHT)
			switch_state(SPINNING_RIGHT);
		else if (current_state == TURNING_LEFT)
			switch_state(SPINNING_LEFT);
		else if (current_state == MOVING_FORWARDS)
			switch_state(STOPPED);
		break;

	case Buttons::Released::BACKWARD:
		if (current_state == TURNING_RIGHT)
			switch_state(SPINNING_RIGHT);
		else if (current_state == TURNING_LEFT)
			switch_state(SPINNING_LEFT);
		else if (current_state == MOVING_BACKWARDS)
			switch_state(STOPPED);
		break;

	case Buttons::Released::RIGHT:
		if (current_state == TURNING_RIGHT)
			previous_state == MOVING_FORWARDS ? switch_state(MOVING_FORWARDS) : switch_state(MOVING_BACKWARDS);
		else if (current_state == SPINNING_RIGHT)
			switch_state(STOPPED);
		break;

	case Buttons::Released::LEFT:
		if (current_state == TURNING_LEFT)
			previous_state == MOVING_FORWARDS ? switch_state(MOVING_FORWARDS) : switch_state(MOVING_BACKWARDS);
		else if (current_state == SPINNING_LEFT)
			switch_state(STOPPED);
		break;

	default:
		break;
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

void move_backward()
{
	digitalWrite(Pins::MotorDriver::IN_1, LOW); // right motors turn backwards
	digitalWrite(Pins::MotorDriver::IN_2, HIGH);
	digitalWrite(Pins::MotorDriver::IN_3, LOW); // left motors turn backwards
	digitalWrite(Pins::MotorDriver::IN_4, HIGH);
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

void turn_right(bool go_backwards)
{
	go_backwards ? move_backward() : move_forward();
	set_speed(0, MAX_SPEED);
}

void turn_left(bool go_backwards)
{
	go_backwards ? move_backward() : move_forward();
	set_speed(MAX_SPEED, 0);
}

void spin_right()
{
	digitalWrite(Pins::MotorDriver::IN_1, LOW); // right motors turn backwards
	digitalWrite(Pins::MotorDriver::IN_2, HIGH);
	digitalWrite(Pins::MotorDriver::IN_3, HIGH); // left motors turn forwards
	digitalWrite(Pins::MotorDriver::IN_4, LOW);
	set_speed(MAX_SPEED, MAX_SPEED);
}

void spin_left()
{
	digitalWrite(Pins::MotorDriver::IN_1, HIGH); // right motors turn forwards
	digitalWrite(Pins::MotorDriver::IN_2, LOW);
	digitalWrite(Pins::MotorDriver::IN_3, LOW); // left motors turn backwards
	digitalWrite(Pins::MotorDriver::IN_4, HIGH);
	set_speed(MAX_SPEED, MAX_SPEED);
}

void switch_state(States new_state)
{
	switch (new_state)
	{
	case MOVING_FORWARDS:
		move_forward();
		break;

	case MOVING_BACKWARDS:
		move_backward();
		break;

	case TURNING_RIGHT:
		turn_right((current_state == MOVING_BACKWARDS || input == Buttons::Pressed::BACKWARD) ? true : false);
		previous_state = current_state;
		break;

	case TURNING_LEFT:
		turn_left((current_state == MOVING_BACKWARDS || input == Buttons::Pressed::BACKWARD) ? true : false);
		previous_state = current_state;
		break;

	case SPINNING_RIGHT:
		spin_right();
		break;

	case SPINNING_LEFT:
		spin_left();
		break;

	case STOPPED:
		stop_motors();
		break;

	default:
		break;
	}
	current_state = new_state;
}
