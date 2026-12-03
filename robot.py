import serial
import time
from threading import Thread
import json
import math
import serial.tools.list_ports
try:
  import cv2 as cv
except:
  pass

#class Robot:
 # def __init__(self,debug=False):
  #  self.absolute_distance_mode=True
  #  self.debug=debug

  # port_name=None
  # ports = list(serial.tools.list_ports.comports())
    #print(ports)
  # for p in ports:
  #   print(p.device, "-", p.description, "-", p.manufacturer)
  #   if(p.description=="Giga" or p.device=="COM3"):
  #     port_name=p.device

  #  if(port_name==None):
  #   print("Error, no arduino found")

  #  self.arduino=serial.Serial(port=port_name, baudrate=115200, timeout=0.1)
  #  time.sleep(2)
    #self.reset_and_home_joints()
class Robot:
  ARDUINO_VID = 0x2341
  GIGA_PID = 0x0266  # verify with debug=True if detection fails

  def __init__(self, port=None, debug=False):
    self.absolute_distance_mode = True
    self.debug = debug

    port_name = port  # lets the user force a port: Robot("COM5")
    board_name = "manually specified port" if port else None

    if port_name is None:
      ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if debug:
          print(p.device, "-", p.description, "-", p.manufacturer,
                  "-", hex(p.vid or 0), hex(p.pid or 0))
          # Exact match: Arduino GIGA
        if p.vid == self.ARDUINO_VID and p.pid == self.GIGA_PID:
          port_name = p.device
          board_name = "Arduino GIGA"
          break
          # Fallback: any Arduino-made board
        if p.vid == self.ARDUINO_VID and port_name is None:
          port_name = p.device
          board_name = "Arduino board"

    if port_name is None:
      raise RuntimeError("No Arduino found. Is it plugged in? "
                           "You can also pass the port manually: Robot('COM5')")

    print(f"Arduino found: {board_name} on {port_name}")

    self.arduino = serial.Serial(port=port_name, baudrate=115200, timeout=0.1)
    time.sleep(2)
      # self.reset_and_home_joints()

  def _read_message(self):
    a=self.arduino.readline()
    data = a.decode('utf-8', errors='ignore')
    return data

  def _print_message_from_serial(self,message):
    print("arduino: "+message)

  def _read_serial_buffer(self):
    message=self._read_message()
    return message.strip()

  def _wait_for_message(self):
    message=self._read_serial_buffer()
    
    while(message==""):
      message=self._read_serial_buffer()
      time.sleep(0.001)

    if(self.debug):
      self._print_message_from_serial(message)
    
    return message

  def _wait_for_conf(self):
    message=self._wait_for_message()
    history=""
    while(message!="ok" and message!="error"):
      history+=message+"\n"
      message=self._wait_for_message()
      

    if message == "error":
      raise Exception(history)

    return message=="ok"
  
  def _get_gcode_arguments_string(self,args,args_represent_pose=True):
    if(args_represent_pose):
      gcode_words=["X","Y","Z","A","B","C"]
    else:
      gcode_words=["I","J","K","L","M","N"]
    s=""
    for i in range(len(args)):
      s=s+gcode_words[i]+str(round(args[i],2))
    return s

  def send_message_and_wait_conf(self,message):
    self.send_message(message)
    return self._wait_for_conf()
  
  def _send_command_followed_by_arguments(self,command,arguments,args_represent_pose):
    message=command+self._get_gcode_arguments_string(arguments,args_represent_pose)
    return self.send_message_and_wait_conf(message)
  
  def _move(self,pose):
    return self._send_command_followed_by_arguments("G1",pose,True)

  def _ask_for_pos_json_and_return_property_value(self,property_name):
    self.send_message("?")
    
    property_value=""
    while(property_value==""):
      message=self._wait_for_message()
      try:
        property_value=json.loads(message)[property_name]
      except:
        pass

    return property_value
  
  def _get_point_in_line_segment(self,p1,p2,rel_pos):
    p=[]
    number_of_indexes=min(len(p1),len(p2))

    for i in range(number_of_indexes):
      p.append(p1[i]+(p2[i]-p1[i])*rel_pos)

    return p

  def _get_dist_between_vectors(self,p1,p2):
    square_dist=0
    for i in range(len(p2)):
      square_dist+=math.pow(p2[i]-p1[i],2)

    return math.sqrt(square_dist)

  def _set_joint_speed_and_get_number_of_iterations(self,p1,p2):
    #self.set_joint_speed(1000)
    distance=self._get_dist_between_vectors(p1,p2)
    N=math.ceil(distance)
    return N
  
  def send_message(self,message):
    self.arduino.write((message+"\n").encode('utf-8'))
    if(self.debug):
      print(message+" sent")

  def reset(self):
    return self.send_message_and_wait_conf("$RST=*")

  def home(self):
    return self.send_message_and_wait_conf("$H")
  
  def probe(self,pose):
    return self._send_command_followed_by_arguments("G38.2",pose,True)
  
  def update_absolute_distance_mode(self,expected_value):
    if(self.absolute_distance_mode != expected_value):
      self.send_message_and_wait_conf(["G91","G90"][expected_value])
      self.absolute_distance_mode=expected_value

  #pose=[x,y,z,pitch (relative to z axis), roll (relative to arm),gripper angle]
  def go_to_pose(self,pose):
    self.update_absolute_distance_mode(True)
    return self._move(pose)
      
  def jog(self,pose):
    self.update_absolute_distance_mode(False)
    return self._move(pose)

  def get_tool_pose(self):
    return self._ask_for_pos_json_and_return_property_value("tool_pose")
  
  def get_angles(self):
    return self._ask_for_pos_json_and_return_property_value("angles")

  def get_extra_sensor_state(self):
    return self._ask_for_pos_json_and_return_property_value("extra_sensor_state")

  #speed in deg/s , 100 deg/s is like a good value
  def set_joint_speed(self,speed):
    message="F"+str(speed)
    self.send_message_and_wait_conf(message)
  
  def linear_move_to_pose(self,p2):
    p1=self.get_tool_pose()
    N=self._set_joint_speed_and_get_number_of_iterations(p1,p2)

    for i in range(N+1):
      intermediate_pose=self._get_point_in_line_segment(p1,p2,i/N)
      self.go_to_pose(intermediate_pose)

  def linear_probe(self,p2):
    self.update_absolute_distance_mode(True)
    p1=self.get_tool_pose()
    N=self._set_joint_speed_and_get_number_of_iterations(p1,p2)
    
    success=False
    i=0
    while(i<=N and success==False):
      intermediate_pose=self._get_point_in_line_segment(p1,p2,i/N)
      success=self.probe(intermediate_pose)
      i+=1

    return success

  def open_gripper(self):
    self.update_absolute_distance_mode(True)
    self.send_message_and_wait_conf("G1C45")

  def close_gripper(self,extra_degrees=0):
    self.update_absolute_distance_mode(True)
    try:
      self.send_message_and_wait_conf("G38.2C0")
    except:
      pass
    self.update_absolute_distance_mode(False)
    self._move([0,0,0,0,0,-extra_degrees])

  def calibrate_gripper(self):
    self.send_message_and_wait_conf("$H")

  def go_to_sleep_pos(self):
    self.send_message_and_wait_conf("G28")

  def set_tool(self,coord): #[x,y,z]
    return self._send_command_followed_by_arguments("G10L2P1",coord,True)

  def reset_angles(self,angles):
    return self._send_command_followed_by_arguments("G92",angles,False)

  def enable_motors(self):
    self.send_message_and_wait_conf("M17")

  def disable_motors(self):
    self.send_message_and_wait_conf("M18")

  def show_video(self):
    cap = cv.VideoCapture(0)

    if(cap.isOpened()):
      while True:
        # Capture frame-by-frame
        ret, frame = cap.read()
    
        if not ret:
            print("Can't receive frame (stream end?). Exiting ...")
            break
        
        cv.imshow('frame',frame)
        if cv.waitKey(1) == ord('q'):
            break
    else:
        print("Cannot open camera, so running without it.")

    cap.release()
    cv.destroyAllWindows()