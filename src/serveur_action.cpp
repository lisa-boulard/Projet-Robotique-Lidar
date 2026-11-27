#include <actionlib/server/simple_action_server.h>
#include <cmath>
#include <ros/ros.h>
#include <tb3_projet_lb/MoveAction.h>

using namespace tb3_projet_lb;
using namespace actionlib;
using namespace ros;

typedef SimpleActionServer<MoveAction> Server;

void execute(const MoveGoalConstPtr &goal, Server *as) {

  MoveResult res;
  MoveFeedback fb;

  ROS_INFO("goal = (%.2f, %.2f) ! ", goal->x, goal->y);

  // Serveur de test : il simule un deplacement d'une seconde par metre
  // (distance entre l'origine et la cible)
  int nb_etapes = (int)std::ceil(std::sqrt(goal->x * goal->x + goal->y * goal->y));

  int count = 0;
  ros::Rate loop_rate(1); // 1 hz

  bool success = true;
  while (count < nb_etapes) {

    // Gestion de la preemption : le client peut annuler l'objectif
    if (as->isPreemptRequested()) {
      ROS_INFO("L'objectif a ete annule (preempted)");
      as->setPreempted();
      success = false;
      break;
    }

    count++;
    fb.distance_restante = nb_etapes - count;
    ROS_INFO("Etape %d/%d | distance restante = %.0f", count, nb_etapes,
             fb.distance_restante);
    as->publishFeedback(fb);

    loop_rate.sleep();
  }

  if (success) {
    res.reached = true;
    res.distance_totale = nb_etapes;
    res.temps_ecoule = count;
    ROS_INFO("objectif atteint !");
    as->setSucceeded(res);
  }
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "serveur_action");
  ros::NodeHandle nh;

  Server server(nh, "moving", boost::bind(&execute, _1, &server), false);

  server.start();

  ROS_INFO("serveur demarre et en attente d'un goal ! ");

  spin();

  return 0;
}