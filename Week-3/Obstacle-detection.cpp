#include <Arduino.h>
#include <LiquidCrystal.h>
#include <NewPing.h>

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

	namespace UltrasonicSensor
	{
		constexpr int TRIG = A2;
		constexpr int ECHO = A3;
	}
}

// LCD variables
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Ultrasonic sensor variables
constexpr int MAX_RANGE = 400; // cm
NewPing ultrasonic_sensor(Pins::UltrasonicSensor::TRIG, Pins::UltrasonicSensor::ECHO, MAX_RANGE);
float distance;
constexpr int DISTANCE_TO_SLOW_DOWN = 100;
constexpr int DISTANCE_TO_STOP = 20;

// Time tracking variables
unsigned long current_time;
unsigned long last_lcd_update;
unsigned long pulse_timer;
constexpr unsigned long PULSE_INTERVAL = 40;
unsigned long stop_timer;
constexpr unsigned long DELAY_BEFORE_REROUTING = 2000;
unsigned long rerouting_timer;
constexpr unsigned long DELAY_FOR_REROUTING = 750;

// Speed variables
constexpr int MAX_SPEED = 150;
constexpr int MIN_SPEED = 100;
constexpr int TURN_SPEED = 150;

enum State
{
	MOVING_FORWRAD,
	MOVING_CLOSE_TO_OBJECT,
	STOPPED,
	REROUTING
} current_state;

void set_speed(int right_speed, int left_speed);
void move_forward();
void stop_motors();
void reroute();
void switch_state(State newState);

void setup()
{
	pinMode(Pins::MotorDriver::EN_A, OUTPUT);
	pinMode(Pins::MotorDriver::EN_B, OUTPUT);
	pinMode(Pins::MotorDriver::IN_1, OUTPUT);
	pinMode(Pins::MotorDriver::IN_2, OUTPUT);
	pinMode(Pins::MotorDriver::IN_3, OUTPUT);
	pinMode(Pins::MotorDriver::IN_4, OUTPUT);

	lcd.begin(16, 2);
	lcd.print("Ready...");
	delay(1000);

	lcd.clear();
	lcd.print("GO!");
	delay(500);

	switch_state(MOVING_FORWRAD);
}

void loop()
{
	current_time = millis();

	if (current_time - pulse_timer < PULSE_INTERVAL)
		return;

	pulse_timer = current_time;

	unsigned int ping = ultrasonic_sensor.ping();
	if (ping == 0)
		distance = 400;
	else
		distance = ultrasonic_sensor.convert_cm(ping);

	switch (current_state)
	{
	case MOVING_FORWRAD:
		if (distance <= DISTANCE_TO_STOP)
			switch_state(STOPPED);
		else if (distance <= DISTANCE_TO_SLOW_DOWN)
			switch_state(MOVING_CLOSE_TO_OBJECT);
		break;

	case MOVING_CLOSE_TO_OBJECT:
		if (distance > DISTANCE_TO_SLOW_DOWN)
			switch_state(MOVING_FORWRAD);
		else if (distance <= DISTANCE_TO_STOP)
			switch_state(STOPPED);
		break;

	case STOPPED:
		if (current_time - stop_timer >= DELAY_BEFORE_REROUTING)
			switch_state(REROUTING);
		else if (distance > DISTANCE_TO_SLOW_DOWN)
			switch_state(MOVING_FORWRAD);
		else if (distance > DISTANCE_TO_STOP)
			switch_state(MOVING_CLOSE_TO_OBJECT);
		break;

	case REROUTING:
		if (current_time - rerouting_timer < DELAY_FOR_REROUTING)
			break;
		else if (distance > DISTANCE_TO_SLOW_DOWN)
			switch_state(MOVING_FORWRAD);
		else if (distance > DISTANCE_TO_STOP)
			switch_state(MOVING_CLOSE_TO_OBJECT);
		else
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
}

void stop_motors()
{
	digitalWrite(Pins::MotorDriver::IN_1, LOW);
	digitalWrite(Pins::MotorDriver::IN_2, LOW);
	digitalWrite(Pins::MotorDriver::IN_3, LOW);
	digitalWrite(Pins::MotorDriver::IN_4, LOW);
	set_speed(0, 0);
}

void reroute()
{
	digitalWrite(Pins::MotorDriver::IN_1, HIGH); // right motors turn forwards
	digitalWrite(Pins::MotorDriver::IN_2, LOW);
	digitalWrite(Pins::MotorDriver::IN_3, LOW); // left motors turn backwards
	digitalWrite(Pins::MotorDriver::IN_4, HIGH);
	set_speed(TURN_SPEED, TURN_SPEED);
}

void switch_state(State newState)
{
	switch (newState)
	{
	case MOVING_FORWRAD:
		lcd.clear();
		lcd.print("Moving forward");
		set_speed(MAX_SPEED, MAX_SPEED);
		move_forward();
		current_state = MOVING_FORWRAD;
		break;

	case MOVING_CLOSE_TO_OBJECT:
		lcd.clear();
		lcd.print("Getting close");
		lcd.setCursor(0, 1);
		lcd.print("to an object");
		set_speed(MIN_SPEED, MIN_SPEED);
		move_forward();
		current_state = MOVING_CLOSE_TO_OBJECT;
		break;

	case STOPPED:
		lcd.clear();
		lcd.print("Stopped");
		lcd.setCursor(0, 1);
		lcd.print("Object too close");
		stop_timer = current_time;
		stop_motors();
		current_state = STOPPED;
		break;

	case REROUTING:
		lcd.clear();
		lcd.print("Rerouting...");
		rerouting_timer = current_time;
		reroute();
		current_state = REROUTING;
		break;

	default:
		break;
	}
}
