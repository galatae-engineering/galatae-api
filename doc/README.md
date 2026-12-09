
# TUTORIEL ROBOT GALATAE

## Chapitre 1 : Connecter et allumer le robot

### Brancher les deux câbles à l'arrière du bras robotique

1.  **Alimentation 24 V** : branchez le câble de l'alimentation du robot sur le bornier à l'arrière du robot. Il doit être du côté droit, là où vous voyez **GND GND 24V 24V**. Branchez l’alimentation à une prise.

2.  **Câble USB** : branchez une extrémité dans le connecteurs USB-C sur le bornier, l’autre extrémité (USB-A) ira dans votre ordinateur.

1.  Vérifiez que les deux connecteurs soient bien enfoncés.

> **⚠ Attention** si vous avez des doutes sur les connexions ou si vous déconnectez un des câbles du robot, demandez de l’aide à un des responsables directement. Une mauvaise connexion peut brûler le mirco-contrôleur.

## Chapitre 2 : Mon premier programme

### Placer le robot en position repos

Avant de lancer un programme, il est très important de placer le bras robotique en **position repos** : les joints sont pliés, comme sur le schéma.

> **Danger** : placez toujours le robot en position repos avant de lancer un programme. Sinon, le robot risque de ne pas savoir où il est et de faire des mouvements imprévisibles. |

<div align="center">
  <img src="images/image1.png" alt="Robot en position repos" width="400">
</div>
Placez les 3 capteurs à effet Hall proches de leur aimant (voir photos). Afin que le robot puisse les retrouver durant le « homing ».

![sensors.png](images/image2.png)

> **⚠ Attention**, pour le capteur à la base du robot, il faudrait bien faire attention à ce que l’aimant soit du côté arrière (côté boitier GALATAE). Dans l’image de gauche le robot est dans la bonne direction.

<div align="center">
  <img src="images/z_axe_magnet.jpeg" alt="Robot en position repos" width="400">
</div>

### Écrire et lancer le programme

Rendez-vous sur github et télécharger galatae-api :

<https://github.com/galatae-engineering>

Téléchargez galatae-api:

![](images/image5.png)

Téléchargez les différentes librairies dont on aura besoin dans le code :

- pyserial
- kivy

Il faut ouvrir le terminal et entrer les codes suivants (un à la fois) :

```
py -m pip install pyserial
py -m pip install kivy
```

Ouvrez un IDE python ( pycharm, vscode,.. )

Dans cet IDE, cliquez sur **File**, puis sur **New Python File**, et copiez-y ce code :

```python
import sys
sys.path.append('../galatae-api')

from robot import Robot

r = Robot()
r.reset()
r.home()
r.set_joint_speed(20) # deg/sec
r.go_to_pose([400, 300, 200, 180, 45]) # [x, y, z (mm), pitch, roll, gripper_angle (deg)]
print(r.get_tool_pose())
r.go_to_sleep_pos()
r.disable_motors()
```

Il faut bien mettre à jour le chemin vers l’API galatae dans le code qu’on utilise :

```python
import sys
sys.path.append('../galatae-api')
```
Doit devenir :

```python
import sys
sys.path.append(r'C:\Users\imane\OneDrive\Documents\Internship\galatae-api')
```

Il faut que vous adaptiez la trajectoire de où vous avez téléchargé l’API sur votre propre ordinateur.

Dans votre IDE, cliquez sur **Run Python File**. Vous devriez voir le robot bouger.

> **⚠ Attention**, avant de commencer à appuyer sur les boutons, attendre 30 secondes que le robot se calibre.

## Le code décortiqué

- from robot import Robot et r = Robot() : établit une communication série avec le robot et créent l'objet r qui sert à le commander.

- `r.reset()` : remise à défaut des variables internes du robot (vitesse etc).

- `r.home()` : met le robot dans une position connue. Toutes les positions suivantes vont être calculées sur base de celle-ci.

- `r.set_joint_speed(20)` : vitesse des articulations, en degrés par seconde.

- `r.go_to_pose([400, 300, 200, 180, 45, 45])` : déplace l'outil à la position [x, y, z (mm), pitch, roll, gripper_angle (deg)]. Le gripper_angle ast l'angle parcouru par chaque doigt de la pince par rapport à sa position fermée.

- `print(r.get_tool_pose())` : affiche la position actuelle de du robot.

- `r.go_to_sleep_pos()` : ramène le robot en position repliée.

- `r.disable_motors()` : coupe les moteurs afin de pouvoir bouger le robot à la main et de réduire la consommation électrique.

### Comment ça fonctionne

Avant d'aller plus loin, il est important de comprendre certains concepts :

- **Dans le robot** : un Arduino gère tout (moteurs, capteurs, etc.).

- **Dans le boîtier de contrôle** : l'ordinateur exécute le code Python, qui utilise les API Galatae.

- **Les API Galatae** traduisent les commandes Python en G-code, les envoient au robot par communication série via le câble USB.

- **Le robot** reçoit le G-code, l'exécute, puis prévient l'ordinateur que c'est fait'.

Par exemple, `r.go_to_pose([400, 300, 200, 180, 45])` envoie G1X400Y300Z200A180B45 à l'Arduino. Celui-ci calcule la cinématique inverse, puis la façon de bouger les moteurs pour atteindre cette position. Une fois arrivé, il envoie « ok » à l'ordinateur : le programme Python sait alors qu'il peut passer à la commande suivante.

La liste des commandes GCODE se trouve sur le Github, mais il n’est pas nécessaire de les connaître si on programme le robot en Python.

![](images/image8.png)

## Chapitre 3 : Mon premier « pick and place »
### Le programme

Mettez le robot en position repos (voir chapitre 2) et lancez ce programme :

> **Danger** : si le robot n'est pas en position repos, il risque de faire n'importe quoi. |

```python
import sys

sys.path.append("../git/galatae-api/")

from robot import Robot


def above(pose, height):
    """Return a copy of the pose, raised by the given height."""
    x, y, z, pitch, roll = pose
    return [x, y, z + height, pitch, roll]


def main():
    # Poses are [x, y, z, pitch, roll] (mm and deg)
    pick_pose = [300, 0, 50, 180, 0]
    place_pose = [0, 300, 150, 180, 0]
    safe_height = 100  # mm of clearance above the pick and place poses

    # Set up the robot
    r = Robot()
    r.reset()
    r.home()
    r.set_joint_speed(20)  # deg/sec

    # Open the gripper before moving to the object
    r.open_gripper()

    # Pick
    r.go_to_pose(above(pick_pose, safe_height))  # Move above the object
    r.go_to_pose(pick_pose)  # Move down to the object
    r.close_gripper(10)  # Grasp the object
    r.go_to_pose(above(pick_pose, safe_height))  # Lift the object
    print("Picked at:", r.get_tool_pose())

    # Place
    r.go_to_pose(above(place_pose, safe_height))  # Move above the target
    r.go_to_pose(place_pose)  # Move down to the target
    r.open_gripper()  # Release the object
    r.go_to_pose(above(place_pose, safe_height))  # Move back up
    print("Placed at:", r.get_tool_pose())

    # Shut down
    r.go_to_sleep_pos()
    r.disable_motors()


main()
```

Voici votre premier pick and place. La pince est dotée d'un capteur infrarouge. La fonction `r.close_gripper(35)` se referme jusqu'à ce que le capteur détecte quelque chose, et chaque doigt continue de se fermer durant 35 degrés supplémentaires (extra_angle). Vous pouvez modifier cette valeur en fonction de l'objet que vous voulez attraper. Si la pince sert l'objet trop fort, vous diminuez cette valeur et inversement.

Bien sûr, il est plus utile de pouvoir définir soi-même ses positions.

### Définir vos propres positions

Vérifiez que le robot est bien en position repos, puis lancez le programme « teleoperate Robot ».

> Lancez « teleoperate Robot » uniquement si le robot est bien en position repos. 

Téléchargez le code sur github :

<https://github.com/galatae-engineering/teleoperate>

Utiliser le code du main.py (copier/coller dans un nouveau python file) ; lorsqu’on utilise le code, il faut adapter sa trajectoire (comme expliqué un peu plus haut dans ce document).

Vous pouvez maintenant bouger le robot en appuyant sur les boutons affichés ou en connectant une manette PS3. Une fenêtre affiche la position en temps réel.

![](images/image9.png)

Vous pouvez ainsi amener le robot jusqu'à l'objet que vous désirez attraper, puis copier la position affichée dans la fenêtre, et la coller à l'endroit où pick_pose est défini. Faites de même pour place_pose.

Vous connaissez maintenant les bases pour programmer le robot. Il est temps de passer aux choses sérieuses, bon amusement !

Idées de défis:

- Connecter une caméra au robot

- Piloter le robot depuis un smartphone.

- Utiliser un LLM pour contrôler le robot en langage naturel.

- Reconnaissance de gestes : contrôler le robot avec sa main devant la webcam (MediaPipe).

>⚠ Attention, lorsque vous terminez, débranchez le câble de l'alimentation.
