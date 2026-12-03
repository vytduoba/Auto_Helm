#include <ArduinoBLE.h>
 
BLEService actuatorService("19b10000-e8f2-537e-4f6c-d104768a1214"); // Service UUID
BLEStringCharacteristic positionCharacteristic("19b10001-e8f2-537e-4f6c-d104768a1214", BLEWrite | BLENotify, 10);    //Set position Characteristic as a string
BLEIntCharacteristic commandCharacteristic("19b10002-e8f2-537e-4f6c-d104768a1214", BLERead | BLEWrite | BLENotify);     //Set command Characteristic as an integer
 
const int Extend_pin = 8;                                     // Connect to L298N Pin In1 or BTS7960 RPWM 
const int Retract_pin = 7;                                    // Connect to L298N Pin In2 or BTS7960 LPWM
const int Position_pin = A0;                                  // This pin will measure the position of the linear actuator
const int redPin = LEDR;                                      // pin to use for the red LED
const int bluePin = LEDB;                                     // pin to use for the blue LED
int command_location = 512;                                   // Commanded position
int actual_location = 0;                                      // Current position
int deadband = 10;            //Used to prevent the actuator from constantly seeking (jittering) decrease number for greater accuracy, increase to reduce the jitter
 
void setup() {
 
  pinMode(Extend_pin, OUTPUT);
  digitalWrite(Extend_pin, LOW);
  pinMode(Retract_pin, OUTPUT);
  digitalWrite(Retract_pin, LOW);
  pinMode(Position_pin, INPUT);
  pinMode(redPin, OUTPUT);
  digitalWrite(redPin, LOW);
  pinMode(bluePin, OUTPUT);
  digitalWrite(bluePin, HIGH);
  
  if (!BLE.begin()) {                                           // begin initialization
    while (1);                                                  // wait until initialization complete
  }
 
  BLE.setLocalName("ActuatorBLE");                              // set advertised local name
  BLE.setAdvertisedService(actuatorService);                    // set advertised service UUID
  actuatorService.addCharacteristic(positionCharacteristic);    // add the position characteristic to the service
  actuatorService.addCharacteristic(commandCharacteristic);     // add the command characteristic to the service
  BLE.addService(actuatorService);                              // add service
  positionCharacteristic.writeValue("???");                     // set the initial value for the position characteristic
  commandCharacteristic.writeValue(0);                          // set the initial value for the command characteristic
  BLE.advertise();                                              // start advertising
  Serial.println("BLE Actuator Waiting to Connect");
}
 
void loop() {
  BLEDevice central = BLE.central();                            // listen for BLE devices to connect:
 
  if (central) {                                                // if a central is connected to peripheral:
    digitalWrite(redPin, HIGH);
    digitalWrite(bluePin, LOW);
     
  while (central.connected()) {                                 // while the central is still connected to peripheral:
    
   actual_location = analogRead(Position_pin);                  //read the actual position from the actuator potentiometer

    if ((actual_location <= command_location + deadband) && (actual_location >= command_location - deadband)){      //if actual is close to commanded position, do nothing
      digitalWrite(Extend_pin, LOW);
      digitalWrite(Retract_pin, LOW);
    }

    if (actual_location > command_location + deadband){         //if too far out, retract
      digitalWrite(Extend_pin, LOW);
      digitalWrite(Retract_pin, HIGH);
    }

    if (actual_location < command_location - deadband){         //if too far in, extend
      digitalWrite(Extend_pin, HIGH);
      digitalWrite(Retract_pin, LOW);
    }

    delay(50);                                                  //small delay helps reduce jitter 
    
    actual_location = map(actual_location, 0, 1023, 0, 100);
    positionCharacteristic.writeValue(String(actual_location));
        if (commandCharacteristic.written()) {
          command_location = commandCharacteristic.value();
        }   
    }
    
      // do this stuff when device disconnects
    digitalWrite(redPin, LOW);
    digitalWrite(bluePin, HIGH);
    digitalWrite(Extend_pin, LOW);
    digitalWrite(Retract_pin, LOW);
  }
   
}
