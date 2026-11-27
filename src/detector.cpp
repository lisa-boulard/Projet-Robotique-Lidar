#include <algorithm>
#include <cfloat>
#include <cmath>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <string>
#include <vector>
#include <visualization_msgs/MarkerArray.h>

using namespace ros;
using namespace std;

// VARIABLES GLOBALES
int NBR_REGION = 8; // Nombre de régions autour du robot (360° / 8)
int SCAN_SAMPLE =
    360; // Nombre de mesures attendues du lidar (1 mesure par degré)
int ANGLE_REGION = 45; // Nombre de mesures par région (360 / 8 = 45)
float SEUIL = 0.5;     // Seuil de détection d'obstacle en mètres
std::vector<float>
    min_distances;           // Distance minimale mesurée dans chaque région
std::vector<bool> obstacles; // true si un obstacle est détecté dans la région
Publisher marker_pub;        // Publisher des marqueurs pour RViz

// PROTOTYPE DES FONCTIONS
float get_minimum(vector<float> data, int debut, int fin, int *indiceMin);

// FONCTION CALLBACK : appelée à chaque nouveau message reçu sur /scan
void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan) {

  float min_region_i =
      FLT_MAX; // Minimum de la région en cours (initialisé au maximum possible)

  min_distances.clear(); // On vide les résultats du scan précédent
  obstacles.clear();

  // si le scan contient moins de 360 mesures, on l'ignore pour éviter de lire
  // hors du tableau
  if ((int)scan->ranges.size() < SCAN_SAMPLE)
    return;

  // on copie le tableau ranges pour pouvoir le modifier
  vector<float> data = scan->ranges;

  // Filtrage des valeurs non valides
  // On les met à 0.0 car get_minimum ignore les valeurs <= 0
  for (int i = 0; i < SCAN_SAMPLE; i++) {
    if (!isfinite(data[i]) || data[i] < scan->range_min ||
        data[i] > scan->range_max)
      data[i] = 0.0;
  }

  visualization_msgs::MarkerArray
      markers; // Tableau qui regroupera tous les éléments à dessiner

  // Minimum dans chaque région   détection de l'obstacle / région
  for (int i = 0; i < NBR_REGION; i++) {
    int debut = i * ANGLE_REGION; // Indice de la première mesure de la région
    int fin =
        debut + ANGLE_REGION - 1; // Indice de la dernière mesure de la région
    int indice_min =
        -1; // Indice du point le plus proche (rempli par get_minimum)

    // Distance minimale parmi les points valides de la région
    min_region_i = get_minimum(data, debut, fin, &indice_min);

    // obstacle si le point le plus proche est trop près
    bool obstacle = (min_region_i <= SEUIL);

    // Stockage des résultats pour la visualisation
    min_distances.push_back(min_region_i);
    obstacles.push_back(obstacle);

    // Calcul de l'angle au milieu exact de la région pour placer le texte
    // proprement
    float angle =
        scan->angle_min + (debut + ANGLE_REGION / 2) * scan->angle_increment;

    visualization_msgs::Marker label;
    label.header.frame_id = scan->header.frame_id; // Repère lié au robot
    label.header.stamp = Time::now(); // Horodatage actuel du message
    label.ns = "labels";              // Nom du groupe de marqueurs dans RViz
    label.id = i; // Identifiant unique (de 0 à 7 pour chaque région)
    label.type = visualization_msgs::Marker::
        TEXT_VIEW_FACING; // Pour avoir le texte toujours face à la caméra
    label.action =
        visualization_msgs::Marker::ADD; // Ajouter ou mettre à jour en fonction
                                         // de lavancement du robot

    // Positionnement du texte en cercle autour du robot (à une distance fixe de
    // 0.8 mètre)
    label.pose.position.x = 0.8 * cos(angle);
    label.pose.position.y = 0.8 * sin(angle);
    label.pose.orientation.w = 1.0; // Orientation par défaut sans rotation
    label.scale.z = 0.1;            // Hauteur des caractères du texte

    // Application de la couleur : Rouge si danger, Vert si zone sûre
    label.color.r = obstacle ? 1.0 : 0.0;
    label.color.g = obstacle ? 0.0 : 1.0;
    label.color.b = 0.0;
    label.color.a = 1.0; // Opacité maximale (totalement visible)

    // message textuel
    char texte[40];
    snprintf(texte, sizeof(texte), "R%d: %.2f m %s", i, min_region_i,
             obstacle ? "DANGER" : "OK");
    label.text = texte;
    label.lifetime = Duration(0.5);   // S'efface automatiquement après 0.5 s
    markers.markers.push_back(label); // Ajout du label dans le tableau global

    if (obstacle) { // Exécuté uniquement si un obstacle est trop proche dans
                    // cette région
      visualization_msgs::Marker sphere;
      sphere.header =
          label.header; // Même repère et même horodatage que le label
      sphere.ns = "lidar_points"; // Nom du groupe de marqueurs des obstacles
      sphere.id = i;              // Identifiant unique (un par région)
      sphere.type = visualization_msgs::Marker::SPHERE; // Forme géométrique
                                                        // d'une sphère 3D
      sphere.action = visualization_msgs::Marker::ADD;

      // Position exacte de l'obstacle grâce à la trigonométrie (distance * cos
      // / sin de l'angle)
      float a = scan->angle_min + indice_min * scan->angle_increment;
      sphere.pose.position.x = min_region_i * cos(a);
      sphere.pose.position.y = min_region_i * sin(a);
      sphere.pose.orientation.w = 1.0;

      // Taille de la sphère (diamètre de 10 cm sur les 3 axes X, Y, Z)
      sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.1;

      // Couleur rouge vif pour matérialiser le danger
      sphere.color.r = 1.0;
      sphere.color.g = 0.0;
      sphere.color.b = 0.0;
      sphere.color.a = 1.0;
      sphere.lifetime = Duration(0.5); // Durée de vie de la sphère
      markers.markers.push_back(
          sphere); // Ajout de la sphère dans le tableau global
    }
  }

  // Publication de tous les marqueurs (textes + sphères) vers RViz sur le topic
  // dédié
  marker_pub.publish(markers);
}

int main(int argc, char **argv) {
  init(argc, argv, "detector"); // Initialisation du noeud ROS nommé "detector"
  NodeHandle nh; // Point d'accès aux fonctions ROS (topics, paramètres)

  Rate loop_rate(10); // Cadence de 10 Hz

  // Abonnement au topic du lidar : à chaque message reçu, scanCallback est
  // appelée
  Subscriber odom_sub = nh.subscribe("/scan", 100, scanCallback);

  // Publication des marqueurs sur le topic lu par RViz (MarkerArray de
  // tb3_lidar.rviz)
  marker_pub =
      nh.advertise<visualization_msgs::MarkerArray>("/lidar_visualization", 10);

  spin(); // Boucle infinie qui attend les messages et appelle le callback

  return 0;
}

// Renvoie la distance minimale entre les indices debut et fin, et son indice
// dans indice_min
float get_minimum(vector<float> data, int debut, int fin, int *indice_min) {

  float min = FLT_MAX;

  for (int i = debut; i <= fin; i++) {
    if (data[i] < min &&
        data[i] > 0.0) { // On ignore les valeurs filtrées (0.0)
      min = data[i];
      *indice_min = i;
    }
  }
  return std::min(10.0f, min); // Plafonne à 10 m si aucune mesure valide
}