#include "ros/init.h"
#include <actionlib/client/simple_action_client.h>
#include <boost/thread.hpp>
#include <geometry_msgs/Pose2D.h>
#include <nav_msgs/Path.h>
#include <tb3_projet_lb/MoveAction.h>
#include <vector>

using namespace actionlib;
using namespace ros;
using namespace std;
using namespace geometry_msgs;
using namespace tb3_projet_lb;

typedef SimpleActionClient<MoveAction> Client;

Pose2D position;
MoveGoal goal;
Client *client_ptr =
    NULL; // pointeur vers le client, utilise dans les callbacks

/**
###  Vecteur pour y stocker des positions
###  Operations possibles :
    trajectoire.size() : retourne la taille du vecteur
    trajectoire.push_back(position) : insere une position a la fin du vecteur
    trajectoire.erase(trajectoire.begin()) : supprime le premier element du
                                             vecteur
    trajectoire[0] : permet l'acces au premier element du vecteur (position
                     de type Pose2D)
**/
std::vector<Pose2D> trajectoire;

bool mission_en_cours = false;
bool point_termine = false;

// Bilan de la mission (cumul des results)
double distance_mission = 0.0;
double temps_mission = 0.0;
int points_atteints = 0;

void spinThread() { ros::spin(); }

void envoyerPointSuivant();

/*
This method is called when the goal completes
*/
void doneCb(const SimpleClientGoalState &s, const MoveResultConstPtr &result) {
  if (s == SimpleClientGoalState::SUCCEEDED) {
    ROS_INFO("Point atteint : %.2f m parcourus en %.1f s",
             result->distance_totale, result->temps_ecoule);
    distance_mission += result->distance_totale;
    temps_mission += result->temps_ecoule;
    points_atteints++;

    // Objectif valide : on retire le premier point et on envoie le suivant
    trajectoire.erase(trajectoire.begin());
    point_termine = true;
  } else {
    ROS_WARN("Objectif non atteint (%s) : mission abandonnee",
             s.toString().c_str());
    trajectoire.clear();
    mission_en_cours = false;
  }
}

/*
 This method is called when the goal becomes active
*/
void activeCb() { ROS_INFO("Goal just went active"); }

/*
This method is called whenever there is data present on feedback channel
*/
void feedback_callback(const MoveFeedbackConstPtr &feedback) {
  ROS_INFO_THROTTLE(
      1.0, "Pos (%.2f, %.2f) | v = %.2f m/s | reste %.2f m | batterie %.0f%%",
      feedback->x_actuel, feedback->y_actuel, feedback->vitesse,
      feedback->distance_restante, feedback->batterie);
}

// Envoie le premier point de la file, ou termine la mission si elle est vide
void envoyerPointSuivant() {
  if (trajectoire.empty()) {
    ROS_INFO("Trajectoire terminee : %d point(s), %.2f m, %.1f s",
             points_atteints, distance_mission, temps_mission);
    mission_en_cours = false;
    return;
  }
  goal.x = trajectoire[0].x;
  goal.y = trajectoire[0].y;
  ROS_INFO("Envoi du point (%.2f, %.2f) | %zu point(s) dans la file", goal.x,
           goal.y, trajectoire.size());
  client_ptr->sendGoal(goal, &doneCb, &activeCb, &feedback_callback);
  mission_en_cours = true;
}

void timerCb(const ros::TimerEvent &) {
  if (!point_termine)
    return;
  point_termine = false;
  envoyerPointSuivant();
}

// Reception d'un itineraire : on extrait les positions (x, y) dans la file
void pathCallback(const nav_msgs::Path::ConstPtr &msg) {
  if (msg->poses.empty())
    return;

  for (size_t i = 0; i < msg->poses.size(); i++) {
    Pose2D p;
    p.x = msg->poses[i].pose.position.x;
    p.y = msg->poses[i].pose.position.y;
    trajectoire.push_back(p);
  }
  ROS_INFO("Trajectoire recue : %zu point(s)", msg->poses.size());

  // Si aucune mission n'est en cours, on demarre
  if (!mission_en_cours) {
    distance_mission = 0.0;
    temps_mission = 0.0;
    points_atteints = 0;
    envoyerPointSuivant();
  }
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "planner");
  ros::NodeHandle nh;

  boost::thread spin_thread(&spinThread);

  // callbacks de l'action par le meme thread que celui du topic : la file
  // trajectoire n'est jamais utilisee par deux threads a la fois.
  Client client("move_action", false);
  client_ptr = &client;

  ROS_INFO("Attente du serveur d'action move_action");
  client.waitForServer();
  ROS_INFO("Serveur connecte. En attente d'une trajectoire sur "
           "/robot_path");
  ROS_INFO("Serveur connecte. En attente d'une trajectoire sur "
           "/consigne_trajectoire");
  // Abonnement au topic de trajectoire (nav_msgs/Path)
  ros::Subscriber sub = nh.subscribe("/robot_path", 10, pathCallback);
  ros::Subscriber sub2 = nh.subscribe("/consigne_trajectoire", 10, pathCallback);
  ros::Timer timer = nh.createTimer(ros::Duration(0.1), timerCb);

  spin_thread.join();
  return 0;
}