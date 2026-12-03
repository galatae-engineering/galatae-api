# Robot

A Python interface for controlling the Galatae Robot arm over a serial connection through GCODE.

## Installation

Requires `pyserial` and optionally `opencv-python` (for `show_video`):

```bash
pip install pyserial opencv-python
```

## Usage

```python
from robot import Robot

r = Robot()
r.reset()
r.calibrate()
r.set_joint_speed(20) # deg/sec
r.go_to_pose([400, 300, 200, 180, 45]) # [x, y, z, pitch, roll] (mm and deg)
print(r.get_tool_pose())
r.go_to_foetus_pos()
r.disable_motors()
```

## API Reference

### `Robot(debug=False)`
Creates a new `Robot` instance. Automatically searches connected serial ports for a device named `"Giga"` and opens a serial connection to it at 115200 baud. Prints an error if no matching device is found. Set `debug=True` to print all messages sent to and received from the board.

### `calibrate()`
Sends the homing command (`$H`), moving the arm to its reference/home position.

### `set_joint_speed(speed)`
Sets the joint movement speed in degrees per second. A value around `50` is a reasonable default.

### `go_to_pose(pose)`
Moves the arm to an absolute `pose` (`[x, y, z, pitch, roll, gripper_angle (optional)]`).

### `linear_move_to_pose(pose)`
Moves the arm in a straight line from its current pose to target pose `pose`, by breaking the path into small incremental steps and calling `go_to_pose` for each one.

### `go_to_foetus_pos()`
Moves the arm to its compact "foetus"/folded rest position (`G28`).

### `get_tool_pose()`
Queries the board and returns the current tool-center-point pose as reported by the firmware.

### `get_angles()`
Queries the board and returns the current joint angles as reported by the firmware.

### `enable_motors()`
Energies the motors (`M17`).

### `disable_motors()`
Disables/de-energizes the motors (`M18`), allowing the arm to be moved freely by hand.

### `set_tool(coord)`
Sets the tool offset coordinates (`[x, y, z]`) on the board (`G10L2P1`).

### `probe(pose)`
Moves toward the given `pose` using a probing G-code command (`G38.2`), typically used to detect contact with a surface. `pose = [x, y, z, pitch, roll, gripper_angle]`.

### `update_absolute_distance_mode(expected_value)`
Switches the board between absolute (`G90`) and relative (`G91`) positioning modes if it isn't already in the requested mode. `expected_value=True` for absolute, `False` for relative.

### `jog(pose)`
Moves the arm by a relative offset (`pose`) from its current position.

### `linear_probe(pose)`
Moves in a straight line from the current pose toward `pose`, probing at each intermediate step, and stops as soon as contact is detected (or the target is reached). Returns `True` if contact was detected.

### `open_gripper(extra_degrees=0)`
Opens the gripper. An optional `extra_degrees` value can be added to open it further than the default position.

### `close_gripper(extra_degrees=0)`
Closes the gripper. An optional `extra_degrees` value can be added to the closing angle.

### `calibrate_gripper()`
Homes/calibrates the gripper (sends `$H`).





### `reset_angles(angles)`
Overrides the current joint angle values without moving the arm (`G92`), effectively re-zeroing the reported position.



### `show_video()`
Opens the default camera (via OpenCV) and displays a live video feed in a window. Press `q` to close it. Does nothing but print a message if no camera is available.

### `send_message(message)`
Sends a raw string message to the Arduino over serial, terminated with a newline. Does not wait for a response.

### `send_message_and_wait_conf(message)`
Sends a raw message and blocks until the board replies with `"ok"` or `"error"`. Returns `True` if the command succeeded, `False` otherwise.

### `reset()`
Sends a full reset command (`$RST=*`) to the board.


# TUTORIEL

# Chapitre 1 : Connecter et allumer le robot

## Brancher les deux câbles à l'arrière du bras robotique

1.  **Alimentation 24 V** : branchez l’alimentation à une prise.

2.  **Câble USB** : branchez une extrémité dans le connecteurs USB C sur le bornier, l’autre extrémité (USB-A) ira dans votre ordinateur.

1.  Vérifiez que les deux connecteurs soient bien enfoncés.

> ⚠ Attention si vous déconnectez un des câbles du robot, demandez de l’aide à un des responsables directement.

# Chapitre 2 : Mon premier programme

## Placer le robot en position repos

Avant de lancer un programme, il est très important de placer le bras robotique en **position repos** : les joints sont pliés, comme sur le schéma.

| **Danger** : placez toujours le robot en position repos avant de lancer un programme. Sinon, le robot risque de ne pas savoir où il est et de faire des mouvements imprévisibles. |
|-----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|

![robot profile.png](images/image1.png)

Placez les 3 capteurs à effet Hall proches de leur aimant (voir photos). Afin que le robot puisse le retrouver durant le « homing ».

![sensors.png](images/image2.png)

⚠ Attention, pour le capteur a la base du robot, il faudrait bien faire attention à ce que l’aimant soit du côté arrière (coté boitier GALATAE). Dans l’image de gauche le robot est dans la bonne direction.

![](images/image3.jpeg) ![](images/image4.jpeg)

## Écrire et lancer le programme

Rendez-vous sur github et télécharger galatae-api :

<https://github.com/galatae-engineering>

Téléchargez galatae-api:

![](images/image5.png)

Téléchargez les différentes library dont on aura besoin dans le code :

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
sys.path.append(r'..galatae-api-main')

from robot import Robot

r = Robot()
r.reset()
r.set_joint_speed(20) # deg/sec
r.go_to_pose([400, 300, 200, 180, 45]) # [x, y, z, pitch, roll] (mm and deg)
print(r.get_tool_pose())
r.go_to_sleep_pos()
r.disable_motors()
```

Il faut bien mettre à jour le chemin vers l’API galatae dans le code qu’on utilise :

![](images/image6.png)

Doit devenir :

![](images/image7.png)

Il faut que tu adaptes la trajectoire de ou tu as téléchargé l’api sur ton propre ordinateur.

Dans ton IDE, cliquez sur **Run Python File**. Vous devriez voir le robot bouger.

## Le code décortiqué

- from robot import Robot et r = Robot() : établit une communication série avec le robot et créent l'objet r qui sert à le commander.

- r.reset() : remise à zéro des variables internes du robot (vitesse etc).

- r.set_joint_speed(20) : vitesse des articulations, en degrés par seconde.

- `r.go_to_pose([400, 300, 200, 180, 45])` : déplace l'outil à la position x, y, z (en mm) avec l'inclinaison pitch et roll (en degrés).

- print(r.get_tool_pose()) : affiche la position actuelle de l'outil.

- r.go_to_sleep_pos() : ramène le robot en position repliée.

- r.disable_motors() : coupe les moteurs.

## Comment ça fonctionne

Avant d'aller plus loin, il est important de comprendre certains concepts :

- **Dans le robot** : un Arduino gère tout (moteurs, capteurs, etc.).

- **Dans le boîtier de contrôle** : ton ordinateur exécute le code Python, qui utilise les API Galatae.

- **Les API Galatae** traduisent les commandes Python en G-code, les envoie au robot par communication série via le câble USB.

- **Le robot** reçoit le G-code, l'exécute, puis prévient le Raspberry Pi que c'est fait.

Par exemple, `r.go_to_pose([400, 300, 200, 180, 45])` envoie G1X400Y300Z200A180B45 à l'Arduino. Celui-ci calcule la cinématique inverse, puis la façon de bouger les moteurs pour atteindre cette position. Une fois arrivé, il envoie « ok » au Raspberry Pi : le programme Python sait alors qu'il peut passer à la commande suivante.

La liste des commandes GCODE se trouve sur le Github, mais il n’est pas nécessaire de les connaître si on programme le robot en Python.

![](images/image8.png)

# Chapitre 3 : Mon premier « pick and place »

## Le programme

Mettez le robot en position repos (voir chapitre 2) et lancez ce programme :

| **Danger** : si le robot n'est pas en position repos, il risque de faire n'importe quoi. |
|------------------------------------------------------------------------------------------|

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
    r.close_gripper()  # Grasp the object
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

Voici votre premier pick and place. Bien sûr, il est plus utile de pouvoir définir soi-même ses positions.

## Définir vos propres positions

Vérifiez que le robot est bien en position repos, puis lancez le programme « teleoperate Robot ».

| **Danger** : lancez « teleoperate Robot » uniquement si le robot est bien en position repos. |
|----------------------------------------------------------------------------------------------|

Téléchargez le code sur github :

<https://github.com/galatae-engineering/teleoperate>

Utiliser le code du main.py (copier/coller dans un nouveau python file) ; lorsqu’on utilise le code, il faut adapter sa trajectoire (comme expliqué un peu plus haut dans ce document).

⚠ Attention, avant de commencer à appuyer sur les boutons, attendre 30 secondes que le robot se calibre.

Vous pouvez maintenant bouger le robot en appuyant sur les boutons affichés ou en connectant une manette PS3. Une fenêtre affiche la position en temps réel.

![](images/image9.png)

Vous pouvez ainsi amener le robot jusqu'à l'objet que vous désirez attraper, puis copier la position affichée dans le code, à l'endroit où pick_pose est défini. Faites de même pour place_pose.

Vous connaissez maintenant les bases pour programmer le robot. Bon amusement !

Idées de défis :

- Connecter une caméra au robot

- Piloter le robot depuis un smartphone.

- Utiliser un LLM pour contrôler le robot en langage naturel.

- **Reconnaissance de gestes** : contrôler le robot avec sa main devant la webcam (MediaPipe).

⚠ Attention, lorsque vous terminez, débranchez le câble de l’alimentation.
