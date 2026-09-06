// --- Encoder Pin Configurations ---
const int LEFT_ENCODER_A = 2;
const int LEFT_ENCODER_B = 12;
const int RIGHT_ENCODER_A = 3;
const int RIGHT_ENCODER_B = 13;

// Volatiles for background interrupt counting
volatile long leftTicks = 0;
volatile long rightTicks = 0;

// --- Timing and RPM Constants ---
unsigned long lastRPMCheckTime = 0;
const unsigned long RPM_INTERVAL = 50; // Calculate RPM every 100ms

// Ticks per full wheel turn (500 PPR * 34 Gear Ratio * 2x Mode)
const float TICKS_PER_REV = 17000.0; 

// Track previous tick counts to find Delta Ticks
long prevLeftTicks = 0;
long prevRightTicks = 0;

bool streamingEnabled = false;

void setup() {
  Serial.begin(115200);
  Serial.print("Encoder Test Program Initialized\n");

  pinMode(LEFT_ENCODER_A, INPUT_PULLUP);
  pinMode(LEFT_ENCODER_B, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_A, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_A), readLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_A), readRightEncoder, RISING);

  lastRPMCheckTime = millis();
}

void loop() {
  // Check if the Raspberry Pi sent a command
  if (Serial.available() > 0) {
    char command = Serial.read();

    // Reset Command
    if (command == 'R') {
      noInterrupts();
      leftTicks = 0;
      rightTicks = 0;
      interrupts();
    }

    // Stop Data Transmit Command
    else if (command == 'S') {
      streamingEnabled = false;
    }

    // Go Data transmit Command
    else if (command == 'G') {
      streamingEnabled = true;
    }
  }

  if (streamingEnabled)
  {
    unsigned long currentTime = millis();

    if (currentTime - lastRPMCheckTime >= RPM_INTERVAL) {
      
      noInterrupts();
      long currentLeftTicks = leftTicks;
      long currentRightTicks = rightTicks;
      interrupts();

      // Calculate the time elapsed in minutes
      float timeElapsedMinutes = (currentTime - lastRPMCheckTime) / 60000.0;

      // Calculate Delta Ticks (pulses since last check)
      long deltaLeft = currentLeftTicks - prevLeftTicks;
      long deltaRight = currentRightTicks - prevRightTicks;

      float rpmLeft = ((float)deltaLeft / TICKS_PER_REV) / timeElapsedMinutes;
      float rpmRight = ((float)deltaRight / TICKS_PER_REV) / timeElapsedMinutes;

      // Format: L_TICKS,L_RPM | R_TICKS,R_RPM
      // Serial.print(" L_RPM:");
      // Serial.print(rpmLeft, 1);
      
      // Serial.print(" R_RPM:");
      // Serial.println(rpmRight, 1);

      // Format: L_RPM,R_RPM (e.g. "125.4,56.2")
      Serial.print(rpmLeft, 1);
      Serial.print(",");
      Serial.println(rpmRight, 1);

      prevLeftTicks = currentLeftTicks;
      prevRightTicks = currentRightTicks;
      lastRPMCheckTime = currentTime;
    }
  }
}


void readLeftEncoder() {
  // Read Pin 2 (Port D, Bit 2) and Pin 12 (Port B, Bit 4)
  boolean stateA = (PIND & B00000100) >> 2;
  boolean stateB = (PINB & B00010000) >> 4;
  
  if (stateA == stateB) 
  {
    leftTicks++;
  }
  else 
  {
    leftTicks--;
  }
}

void readRightEncoder() {
  // Read Pin 2 (Port D, Bit 2) and Pin 12 (Port B, Bit 4)
  boolean stateA = (PIND & B00001000) >> 3;
  boolean stateB = (PINB & B00100000) >> 5;
  
  if (stateA == stateB) 
  {
    rightTicks++;
  }
  else 
  {
    rightTicks--;
  }
}