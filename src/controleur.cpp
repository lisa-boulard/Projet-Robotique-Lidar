#include <actionlib/server/simple_action_server.h>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int8.h>
#include <std_msgs/String.h>
#include <std_srvs/Empty.h>
#include <string>
#include <tb3_projet_lb/MoveAction.h>
#include <tb3_projet_lb/set_behavior.h>
#include <tf/tf.h>
#include <tf/transform_datatypes.h>

#define FREQUENCY 15
#define MAX_LINEAR_SPEED 0.07
#define MAX_ANGULAR_SPEED 4
#define LINEAR_SPEED 0.1
#define ANGULAR_SPEED 0.1

using namespace ros;
using namespace tf;

typedef actionlib::SimpleActionServer<tb3_projet_lb::MoveAction> Server;

enum NavigationMode {
  MODE_MANUEL = 0,
  MODE_AUTO_STANDARD = 1,
  MODE_AUTO_TURBO = 2
};

bool setBehaviorCallback(tb3_projet_lb::set_behavior::Request &req,
                         tb3_projet_lb::set_behavior::Response &res);
void execute(const tb3_projet_lb::MoveGoalConstPtr &goal, Server *as);
void sigintHandler(int sig);
void send_msg(std_msgs::String msg);
void avancer(double v);
void arreter();
void reculer(double v);
void pivoter(double z);
void move();
void keyboardCallback(const std_msgs::Int8::ConstPtr &msg);
void odomCallback(const nav_msgs::Odometry::ConstPtr &msg);
float cal_delta_Theta(float _theta, float _theta0);
void controle_position();
void controle_angular();

Publisher log_pub;
Publisher cmd_vel_pub;
Publisher reset_odom_pub;
double linear_speed = LINEAR_SPEED;
double angular_speed = ANGULAR_SPEED;
double frequence = FREQUENCY;
double max_linear_speed = 0.15;

double x = 0.0;
double y = 0.0;
double theta = 0.0;

double x_target = 1;
double y_target = 1;
double theta_target = 0;

const double POS_TOLERANCE = 0.02;
const double ANGLE_TOLERANCE = 0.05;

bool target_reached = true;
bool target_angle_reached = false;

double battery_level = 100.0;         // batterie simulee (%)
double current_speed = 0.0;           // vitesse lineaire courante
const double BATTERY_PER_METER = 2.0; // % consommes par metre
const double INTEGRAL_MAX = 0.4;      // anti-windup du PID de position

double Kp_pos = 0.5;
double Ki_pos = 0.05;
double Kd_pos = 0.05;

double Kp_angle = 0.5;
double Ki_angle = 0.0;
double Kd_angle = 0.05;

double prev_error_x = 0.0;
double integral_x = 0.0;

double prev_error_angle = 0.0;
double integral_angle = 0.0;

NavigationMode current_mode = MODE_AUTO_STANDARD;


enum AvoidPolicy { POLICY_ARRET = 0, POLICY_CONTOURNEMENT = 1 };
AvoidPolicy avoid_policy = POLICY_ARRET;
double obstacle_front = 10.0;           // mis a jour par scanCallback
const double OBSTACLE_TURBO_DIST = 0.5;
const double OBSTACLE_STOP_DIST = 0.3;  // politique arret simple
 

char last_key = 0;

void send_msg(std_msgs::String msg) { log_pub.publish(msg); }

void avancer(double v) {
  geometry_msgs::Twist twist;
  if (v > MAX_LINEAR_SPEED)
    v = MAX_LINEAR_SPEED;
  if (v < -MAX_LINEAR_SPEED)
    v = -MAX_LINEAR_SPEED;

  twist.linear.x = v;
  twist.linear.y = 0.0;
  twist.linear.z = 0.0;
  twist.angular.x = 0.0;
  twist.angular.y = 0.0;
  twist.angular.z = 0.0;

  cmd_vel_pub.publish(twist);
}

void pivoter(double z) {
  geometry_msgs::Twist twist;
  if (z > MAX_ANGULAR_SPEED)
    z = MAX_ANGULAR_SPEED;
  if (z < -MAX_ANGULAR_SPEED)
    z = -MAX_ANGULAR_SPEED;

  twist.linear.x = 0.0;
  twist.linear.y = 0.0;
  twist.linear.z = 0.0;
  twist.angular.x = 0.0;
  twist.angular.y = 0.0;
  twist.angular.z = z;

  cmd_vel_pub.publish(twist);
}

void arreter() {
  geometry_msgs::Twist twist;
  twist.linear.x = 0.0;
  twist.angular.z = 0.0;

  cmd_vel_pub.publish(twist);
}

void reculer(double v) {
  geometry_msgs::Twist twist;
  if (v > MAX_LINEAR_SPEED)
    v = MAX_LINEAR_SPEED;

  twist.linear.x = -v;
  twist.linear.y = 0.0;
  twist.linear.z = 0.0;
  twist.angular.x = 0.0;
  twist.angular.y = 0.0;
  twist.angular.z = 0.0;

  cmd_vel_pub.publish(twist);
}


void scanCallback(const sensor_msgs::LaserScan::ConstPtr &s) {
  double m = 10.0;
  int n = s->ranges.size();
  if (n == 0)
    return;
  for (int k = -15; k <= 15; k++) { // secteur avant d'environ +/-15 deg
    int i = (k + n) % n;
    float r = s->ranges[i];
    if (r >= s->range_min && r <= s->range_max && r < m)
      m = r;
  }
  obstacle_front = m;
}

bool setBehaviorCallback(tb3_projet_lb::set_behavior::Request &req,
                         tb3_projet_lb::set_behavior::Response &res) {
  const std::string &b = req.behavior;
  res.success = false;
  res.current_mode = current_mode;

  // Politique d'evitement d'obstacle
  if (b == "arret" || b == "contournement") {
    avoid_policy = (b == "arret") ? POLICY_ARRET : POLICY_CONTOURNEMENT;
    res.success = true;
    res.message = "Politique d'evitement : " + b;
    ROS_INFO("Service : politique d'evitement = %s", b.c_str());
    return true;
  }

  // Choix du mode : behavior prioritaire, sinon le champ mode
  int mode;
  if (b == "manuel" || b == "MANUEL")
    mode = MODE_MANUEL;
  else if (b == "auto_standard" || b == "standard")
    mode = MODE_AUTO_STANDARD;
  else if (b == "auto_turbo" || b == "turbo")
    mode = MODE_AUTO_TURBO;
  else if (b.empty())
    mode = req.mode;
  else {
    res.message = "Comportement inconnu : " + b;
    return true;
  }

  if (mode < MODE_MANUEL || mode > MODE_AUTO_TURBO) {
    res.message = "Mode inconnu. Utilisez 0, 1 ou 2.";
    return true;
  }

  // Refus de securite pour le turbo
  if (mode == MODE_AUTO_TURBO) {
    if (battery_level < 20.0) {
      res.message = "Refuse : batterie inferieure a 20 %";
      return true;
    }
    if (obstacle_front < OBSTACLE_TURBO_DIST) {
      res.message = "Refuse : obstacle trop proche";
      return true;
    }
  }

  current_mode = (NavigationMode)mode;
  if (mode == MODE_AUTO_STANDARD)
    max_linear_speed = 0.15;
  if (mode == MODE_AUTO_TURBO)
    max_linear_speed = 0.22;
  res.success = true;
  res.current_mode = mode;
  res.message = "Mode applique";
  ROS_INFO("Service : mode = %d", mode);
  return true;
}

void execute(const tb3_projet_lb::MoveGoalConstPtr &goal, Server *as) {
  tb3_projet_lb::MoveResult res;
  tb3_projet_lb::MoveFeedback fb;

  ROS_INFO("Action recue : cible (%.2f, %.2f)", goal->x, goal->y);

  x_target = goal->x;
  y_target = goal->y;
  integral_x = 0.0;
  integral_angle = 0.0;
  prev_error_x = sqrt(pow(x_target - x, 2) + pow(y_target - y, 2));
  target_angle_reached = false;
  target_reached = false;

  double prev_x = x, prev_y = y;
  double distance_totale = 0.0;
  ros::Time t_debut = ros::Time::now();
  ros::Rate loop_rate(frequence);

  while (ros::ok() && !target_reached) {

    if (as->isPreemptRequested()) {
      ROS_INFO("Objectif annule (preempted).");
      target_reached = true; 
      arreter();
      as->setPreempted();
      return;
    }
    if (current_mode == MODE_MANUEL) {
      arreter();
      as->setAborted(res, "Passage en mode manuel");
      return;
    }

    double pas = std::hypot(x - prev_x, y - prev_y);
    distance_totale += pas;
    battery_level -= pas * BATTERY_PER_METER;
    if (battery_level < 0.0)
      battery_level = 0.0;
    prev_x = x;
    prev_y = y;

    fb.x_actuel = x;
    fb.y_actuel = y;
    fb.vitesse = current_speed;
    fb.distance_restante = sqrt(pow(x_target - x, 2) + pow(y_target - y, 2));
    fb.batterie = battery_level;
    as->publishFeedback(fb);

    loop_rate.sleep();
  }

  if (current_mode == MODE_MANUEL) {
    arreter();
    as->setAborted(res, "Passage en mode manuel");
    return;
  }

  if (target_reached) {
    res.reached = true;
    res.distance_totale = distance_totale;
    res.temps_ecoule = (ros::Time::now() - t_debut).toSec();
    ROS_INFO("Cible atteinte : %.2f m en %.1f s", res.distance_totale,
             res.temps_ecoule);
    as->setSucceeded(res);
  }
}

float cal_delta_Theta(float _theta, float _theta0) {
  float theta, theta0, delta_theta;

  if (_theta < 0)
    theta = _theta + 2 * M_PI;
  else
    theta = _theta;

  if (_theta0 < 0)
    theta0 = _theta0 + 2 * M_PI;
  else
    theta0 = _theta0;

  delta_theta = theta - theta0;

  if (delta_theta < -M_PI) {
    delta_theta = delta_theta + 2 * M_PI;
  } else {
    if (delta_theta >= M_PI) {
      delta_theta = delta_theta - 2 * M_PI;
    }
  }
  return delta_theta;
}

void controler_position() {
  if (target_reached) {
    arreter();
    return;
  }
  double error = sqrt(pow(x_target - x, 2) + pow(y_target - y, 2));

  if (error <= POS_TOLERANCE) {
    arreter();
    target_reached = true;
    ROS_INFO("Cible (x=%.2f, y=%.2f) atteinte avec succes ", x_target,
             y_target);
    return;
  }

  double cap = atan2(y_target - y, x_target - x);
  double err_cap = cal_delta_Theta(cap, theta);

  if (error > 0.15 && std::abs(err_cap) > 0.6) {
    target_angle_reached = false;
    return;
  }

  double dt = 1.0 / frequence;
  double P = Kp_pos * error;
  double derivative = (error - prev_error_x) / dt;
  double D = Kd_pos * derivative;
  prev_error_x = error;

  if (P + D < max_linear_speed)
    integral_x += error * dt;
  if (integral_x > INTEGRAL_MAX)
    integral_x = INTEGRAL_MAX;
  double I = Ki_pos * integral_x;

  double v_cmd = P + I + D;
  if (v_cmd > max_linear_speed)
    v_cmd = max_linear_speed;
  if (v_cmd < 0.0)
    v_cmd = 0.0;

  double w = 0.0;
  if (error > 0.10) {
    w = 1.5 * err_cap;
    if (w > 1.0)
      w = 1.0;
    if (w < -1.0)
      w = -1.0;
  }
  geometry_msgs::Twist twist;
  twist.linear.x = v_cmd;
  twist.angular.z = w;
  cmd_vel_pub.publish(twist);

  ROS_INFO_THROTTLE(0.5,
                    "Distance restante: %.2f | Pos: (%.2f, %.2f) | V_cmd: %.2f",
                    error, x, y, v_cmd);
}

void controler_angle() {
  theta_target = atan2((y_target - y), (x_target - x));

  if (target_angle_reached) {
    arreter();
    return;
  }

  double delta_theta = cal_delta_Theta(theta_target, theta);

  if (std::abs(delta_theta) <= ANGLE_TOLERANCE) {
    arreter();
    target_angle_reached = true;
    ROS_INFO("Angle cible theta = %.2f rad atteint ", theta_target);
    return;
  }

  double dt = 1.0 / frequence;
  double P = Kp_angle * delta_theta;

  integral_angle += delta_theta * dt;
  double I = Ki_angle * integral_angle;

  double derivative = (delta_theta - prev_error_angle) / dt;
  double D = Kd_angle * derivative;

  prev_error_angle = delta_theta;
  double ang_cmd = P + I + D;

  pivoter(ang_cmd);

  ROS_INFO_THROTTLE(
      0.5, "[ANGLE] Cible: %.2f | Theta: %.2f | Diff: %.2f | W_cmd: %.2f",
      theta_target, theta, delta_theta, ang_cmd);
}

void move() {
  switch (current_mode) {
  case MODE_AUTO_STANDARD:
  case MODE_AUTO_TURBO: {
    if (avoid_policy == POLICY_ARRET && obstacle_front < OBSTACLE_STOP_DIST) {
      ROS_WARN_THROTTLE(1.0, "Obstacle a %.2f m : arret de securite", obstacle_front);
      arreter();
      break;
    }
    if (!target_angle_reached) {
      controler_angle();
    } else if (!target_reached) {
      controler_position();
    } else {
      arreter();
    }
    break;
  }
  case MODE_MANUEL: {
    target_reached = true;
    if (last_key == 'z' || last_key == 'Z') {
      avancer(linear_speed);
    } else if (last_key == 's' || last_key == 'S') {
      reculer(linear_speed);
    } else if (last_key == 'q' || last_key == 'Q') {
      pivoter(angular_speed);
    } else if (last_key == 'd' || last_key == 'D') {
      pivoter(-angular_speed);
    } else if (last_key == 'o' || last_key == 'O' || last_key == ' ') {
      arreter();
    }
    break;
  }
  }
}

void odomCallback(const nav_msgs::Odometry::ConstPtr &msg) {
  x = msg->pose.pose.position.x;
  y = msg->pose.pose.position.y;
  theta = tf::getYaw(msg->pose.pose.orientation);
  current_speed = msg->twist.twist.linear.x;

  ROS_INFO_THROTTLE(1.0, "Odom -> x: %.2f, y: %.2f, theta: %.2f rad", x, y,
                    theta);
}

void keyboardCallback(const std_msgs::Int8::ConstPtr &msg) {
  last_key = msg->data;

  if (last_key == 'm' || last_key == 'M') {
    current_mode = MODE_MANUEL;
    ROS_INFO("Mode passe en : MANUEL");
  } else if (last_key == 'a' || last_key == 'A') {
    current_mode = MODE_AUTO_STANDARD;
    ROS_INFO("Mode passe en : AUTONOME STANDARD");
  } else if (last_key == '+' || last_key == '=') {
    linear_speed += 0.02;
    if (linear_speed > MAX_LINEAR_SPEED)
      linear_speed = MAX_LINEAR_SPEED;
  } else if (last_key == '-' || last_key == '_') {
    linear_speed -= 0.02;
    if (linear_speed < 0.01)
      linear_speed = 0.01;
  } else if (last_key == '*' || last_key == '8') {
    angular_speed += 0.1;
    if (angular_speed > MAX_ANGULAR_SPEED)
      angular_speed = MAX_ANGULAR_SPEED;
  } else if (last_key == '/' || last_key == ':') {
    angular_speed -= 0.1;
    if (angular_speed < 0.1)
      angular_speed = 0.1;
  }
}

int main(int argc, char **argv) {

  signal(SIGINT, sigintHandler);
  ros::init(argc, argv, "controleur", ros::init_options::NoSigintHandler);

  NodeHandle nh;

  ServiceServer service =
      nh.advertiseService("/set_behavior", setBehaviorCallback);
  ROS_INFO("Service /set_behavior pret a recevoir des commandes.");

  Subscriber sub = nh.subscribe("/keyboard_input", 1000, keyboardCallback);
  Subscriber sub_odom = nh.subscribe("/odom", 1000, odomCallback);
  Subscriber sub_scan = nh.subscribe("/scan", 10, scanCallback);

  Server server(nh, "move_action", boost::bind(&execute, _1, &server), false);
  server.start();
  ROS_INFO("Serveur d'action /move_action pret.");

  log_pub = nh.advertise<std_msgs::String>("/log", 1000);
  cmd_vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1000);

  Rate loop_rate(frequence);

  while (ok()) {
    std_msgs::String log_msg;
    log_msg.data = "Noeud controleur actif";
    send_msg(log_msg);

    move();

    spinOnce();
    loop_rate.sleep();
  }
  return 0;
}

void sigintHandler(int sig) {
  ROS_INFO("Exiting program gracefully ...");
  arreter();

  std_msgs::String stop_msg;
  stop_msg.data = "Arret du controleur";
  send_msg(stop_msg);

  shutdown();
}