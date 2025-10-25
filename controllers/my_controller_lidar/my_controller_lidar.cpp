#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/Lidar.hpp>
#include <webots/GPS.hpp>
#include <webots/InertialUnit.hpp>
#include <iostream>
#include <vector>
#include <fstream>
#include <cmath>
#include <cstdlib>
#include <ctime>

#define TIME_STEP 64
#define SAFE_DISTANCE 0.1
#define FORWARD_SPEED 3.0
#define TURN_SPEED 2.0

#define RANDOM_TURN_TRIGGER_STEPS 200
#define RANDOM_TURN_DURATION_STEPS 30
#define AVOID_DURATION_STEPS 50

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
using namespace webots;

enum ReactiveState
{
  DRIVING,
  AVOIDING,
  RANDOM_TURNING
};

int main()
{
  Robot robot;
  srand(time(NULL));

  std::ofstream("map_points.txt", std::ios::trunc).close();
  std::ofstream("robot_pos.txt", std::ios::trunc).close();
  std::cout << "Archivos anteriores limpiados." << std::endl;

  Motor *leftMotor = robot.getMotor("left wheel motor");
  Motor *rightMotor = robot.getMotor("right wheel motor");
  leftMotor->setPosition(INFINITY);
  rightMotor->setPosition(INFINITY);
  leftMotor->setVelocity(0.0);
  rightMotor->setVelocity(0.0);

  Lidar *lidar = robot.getLidar("lidar");
  lidar->enable(TIME_STEP);
  lidar->enablePointCloud();
  int lidarResolution = lidar->getHorizontalResolution();
  float fov = lidar->getFov();
  float maxRange = lidar->getMaxRange();
  float minRange = lidar->getMinRange();

  GPS *gps = robot.getGPS("gps");
  gps->enable(TIME_STEP);
  InertialUnit *imu = robot.getInertialUnit("imu");
  imu->enable(TIME_STEP);

  std::ofstream map_file("map_points.txt", std::ios::app);
  std::cout << "Guardando puntos del mapa en map_points.txt..." << std::endl;
  ReactiveState currentState = DRIVING;
  int state_timer = 0;
  int current_turn_direction = 1;
  std::cout << "Iniciando exploración reactiva." << std::endl;
  while (robot.step(TIME_STEP) != -1)
  {
    const float *rangeImage = lidar->getRangeImage();
    const double *gps_values = gps->getValues();
    const double *imu_values = imu->getRollPitchYaw();
    double robot_x_map = gps_values[0];
    double robot_y_map = gps_values[2];
    double robot_angle_from_west = -imu_values[2];

    std::ofstream robot_pos("robot_pos.txt", std::ios::trunc);
    robot_pos << robot_x_map << " " << robot_y_map << "\n";
    robot_pos.close();

    double lidar_zero_global_angle = robot_angle_from_west + (M_PI / 2.0);
    bool obstacle_left_front = false;
    bool obstacle_right_front = false;
    int front_center_idx = lidarResolution / 2;
    int scan_arc_half_width = lidarResolution / 4;
    int front_start_idx = front_center_idx - scan_arc_half_width;
    int front_end_idx = front_center_idx + scan_arc_half_width;

    for (int i = 0; i < lidarResolution; ++i)
    {
      float distance = rangeImage[i];
      bool in_front_arc = false;

      if (front_start_idx < 0)
        in_front_arc = (i >= (lidarResolution + front_start_idx)) || (i <= front_end_idx);
      else if (front_end_idx >= lidarResolution)
        in_front_arc = (i >= front_start_idx) || (i <= (front_end_idx % lidarResolution));
      else
        in_front_arc = (i >= front_start_idx && i <= front_end_idx);

      if (in_front_arc && distance < SAFE_DISTANCE)
      {
        if (i < front_center_idx || (front_start_idx < 0 && i > (lidarResolution + front_start_idx)))
          obstacle_right_front = true;
        else
          obstacle_left_front = true;
      }

      if (distance > maxRange * 0.98 || distance < minRange)
        continue;

      float beam_angle = ((float)i / (lidarResolution - 1)) * fov - (fov / 2.0f);
      double global_angle = lidar_zero_global_angle + beam_angle;
      double global_x = robot_x_map + distance * cos(global_angle);
      double global_y = robot_y_map + distance * sin(global_angle);

      map_file << global_x << " " << global_y << "\n";
    }

    double leftSpeed = 0.0;
    double rightSpeed = 0.0;

    switch (currentState)
    {
    case DRIVING:
      leftSpeed = FORWARD_SPEED;
      rightSpeed = FORWARD_SPEED;

      if (obstacle_left_front || obstacle_right_front)
      {
        currentState = AVOIDING;
        state_timer = AVOID_DURATION_STEPS;
        if (obstacle_left_front && obstacle_right_front)
          current_turn_direction = 1;
        else if (obstacle_left_front)
          current_turn_direction = 1;
        else
          current_turn_direction = -1;
        std::cout << "STATE: -> AVOIDING (Girando " << (current_turn_direction > 0 ? "Derecha" : "Izquierda") << ")" << std::endl;
      }
      else if (state_timer > RANDOM_TURN_TRIGGER_STEPS)
      {
        currentState = RANDOM_TURNING;
        state_timer = RANDOM_TURN_DURATION_STEPS;
        current_turn_direction = (rand() % 2 == 0) ? 1 : -1;
        std::cout << "STATE: -> RANDOM_TURNING (Girando " << (current_turn_direction > 0 ? "Derecha" : "Izquierda") << ")" << std::endl;
      }
      else
      {
        state_timer++;
      }
      break;

    case AVOIDING:
      leftSpeed = TURN_SPEED * current_turn_direction;
      rightSpeed = -TURN_SPEED * current_turn_direction;

      if (state_timer <= 0)
      {
        currentState = DRIVING;
        state_timer = 0;
        std::cout << "STATE: -> DRIVING" << std::endl;
      }
      else
      {
        state_timer--;
      }
      break;

    case RANDOM_TURNING:
      leftSpeed = TURN_SPEED * current_turn_direction;
      rightSpeed = -TURN_SPEED * current_turn_direction;

      if (obstacle_left_front || obstacle_right_front)
      {
        currentState = AVOIDING;
        state_timer = AVOID_DURATION_STEPS;
        std::cout << "STATE: (Anulado) -> AVOIDING" << std::endl;
      }
      else if (state_timer <= 0)
      {
        currentState = DRIVING;
        state_timer = 0;
        std::cout << "STATE: -> DRIVING" << std::endl;
      }
      else
      {
        state_timer--;
      }
      break;
    }

    leftMotor->setVelocity(leftSpeed);
    rightMotor->setVelocity(rightSpeed);
  }

  map_file.close();
  std::cout << "Mapeo finalizado. Archivos 'map_points.txt' y 'robot_pos.txt' guardados." << std::endl;
  return 0;
}