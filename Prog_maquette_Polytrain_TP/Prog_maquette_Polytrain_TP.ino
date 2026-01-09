
#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <Servo.h>

// Capteurs/boutons du monorail (X1, X2, X3)
#define X1_PIN 33
#define X2_PIN 31
#define X3_PIN 27

#define X2_ETU 23
#define X3_ETU 32

// Fin de course trains (4 boutons)
#define FCA_DECH_PIN 43
#define FCA_PROD_PIN 47
#define FCB_DECH_PIN 41
#define FCB_PROD_PIN 45

// Boutons Start par train
#define BTN_START_A 36
#define BTN_START_B 44

// Feux - entrées manuelles (pour tester) et sorties LED
#define FeuA_entre_vert A1
#define FeuA_entre_rouge A0
#define FeuB_entre_vert A3
#define FeuB_entre_rouge A2

#define FeuA_sortie_vert 49
#define FeuA_sortie_rouge 29
#define FeuB_sortie_vert 37
#define FeuB_sortie_rouge 39

// Feux logiques
#define R1_PIN FeuA_sortie_rouge
#define V1_PIN FeuA_sortie_vert
#define R2_PIN FeuB_sortie_rouge
#define V2_PIN FeuB_sortie_vert

// Moteur Train A
#define TA_I1 50
#define TA_I2 48

// Moteur Train B
#define TB_I1 42
#define TB_I2 40

// Sorties pour étudiants
#define X1_OUT 22
#define X2_OUT 24
#define X3_OUT 26
#define dtA A8
#define dtB A9

#define servoA 35
#define servoB 25

const int T1 = 40;
const int T4 = 40;
const int T2 = 250;
const int T3 = 1000;
const int T5 = 400;
const int T6 = 1300;

//nombre de séquences
const int n1 = 1;    // A Decharg_prod
const int n2 = 2;    // A Prod_decharg
const int n3 = 2;    // B Prod_decharg
const int n4 = 1;    // B Decharg_Prod

volatile bool cmdStartTrainA = false;
volatile bool cmdStopTrainA  = false;
volatile bool cmdStartTrainB = false;
volatile bool cmdStopTrainB  = false;

volatile bool trainARunning = false;
volatile bool trainBRunning = false;

volatile bool Train_A_demarre = false;
volatile bool Train_B_demarre = false;

volatile bool TA_Decharg_Prod = false;
volatile bool TA_Prod_Decharg = false;

volatile bool TB_Decharg_Prod = false;
volatile bool TB_Prod_Decharg = false;

volatile bool FeuA_avance = false;
volatile bool FeuA_stop   = false;
volatile bool FeuB_avance = false;
volatile bool FeuB_stop   = false;

volatile bool FCA_decharg_pressed = false;
volatile bool FCA_prod_pressed   = false;
volatile bool FCB_decharg_pressed = false;
volatile bool FCB_prod_pressed   = false;

volatile bool X1_pressed = false;
volatile bool X2_pressed = false;
volatile bool X3_pressed = false;
Servo ServoA;  
Servo ServoB; 

enum Direction { DECHARG_PROD, PROD_DECHARG };
volatile Direction dirTrainA = DECHARG_PROD; // initial: A fait decharg -> prod
volatile Direction dirTrainB = PROD_DECHARG; // initial: B fait prod -> decharg

enum TrainState { Q0, Q1, Q2 };
TrainState TrainAState = Q2;
TrainState TrainBState = Q2;

volatile int TA_STOP = 1; // 0 = marche, 1 = stop , peut-être obsolète

void TaskMonorailFSM(void *pvParameters);
void TaskTrainA(void *pvParameters);
void TaskTrainB(void *pvParameters);
void TaskFeuxManual(void *pvParameters);

void Train_A_decharg_prod();      
void Train_A_prod_decharg();      
void Train_A_stop_decharg_prod(); 
void Train_A_stop_prod_decharg(); 

void Train_B_prod_decharg();      
void Train_B_decharg_prod();      
void Train_B_stop_prod_decharg(); 
void Train_B_stop_decharg_prod(); 

void setup() {
  Serial.begin(9600);
  ServoA.attach(servoA); // Pin 36 utilisée par le servomoteur1
  ServoB.attach(servoB); // Pin 37 utilisée par le servomoteur2
  init_ServoA ();
  init_ServoB ();

  // pins entrées capteurs
  // pinMode(X1_PIN, INPUT_PULLUP);
  // pinMode(X2_PIN, INPUT_PULLUP);
  // pinMode(X3_PIN, INPUT_PULLUP);

  // // pins entrées capteurs TP
  // pinMode(X2_ETU, INPUT_PULLUP);
  // pinMode(X3_ETU, INPUT_PULLUP);
  pinMode(X1_PIN, INPUT);
  pinMode(X2_PIN, INPUT);
  pinMode(X3_PIN, INPUT);

  // pins entrées capteurs TP
  pinMode(X2_ETU, INPUT);
  pinMode(X3_ETU, INPUT);

  // Sorties TP
  pinMode(dtA,OUTPUT);
  pinMode(dtB,OUTPUT);
  pinMode(X1_OUT,OUTPUT);
  pinMode(X2_OUT,OUTPUT);
  pinMode(X3_OUT,OUTPUT);

  // fins de courses
  pinMode(FCA_DECH_PIN, INPUT_PULLUP);
  pinMode(FCA_PROD_PIN, INPUT_PULLUP);
  pinMode(FCB_DECH_PIN, INPUT_PULLUP);
  pinMode(FCB_PROD_PIN, INPUT_PULLUP);

  // boutons start
  pinMode(BTN_START_A, INPUT_PULLUP);
  pinMode(BTN_START_B, INPUT_PULLUP);

  // feux entrées
  pinMode(FeuA_entre_vert, INPUT_PULLUP);
  pinMode(FeuA_entre_rouge, INPUT_PULLUP);
  pinMode(FeuB_entre_vert, INPUT_PULLUP);
  pinMode(FeuB_entre_rouge, INPUT_PULLUP);

  // feux sorties (LED)
  pinMode(FeuA_sortie_vert, OUTPUT);
  pinMode(FeuA_sortie_rouge, OUTPUT);
  pinMode(FeuB_sortie_vert, OUTPUT);
  pinMode(FeuB_sortie_rouge, OUTPUT);

  // moteurs
  pinMode(TA_I1, OUTPUT);
  pinMode(TA_I2, OUTPUT);
  pinMode(TB_I1, OUTPUT);
  pinMode(TB_I2, OUTPUT);

  // Création des tâches
  xTaskCreate(TaskMonorailFSM, "FSM_Mono", 512, NULL, 5, NULL);       // automate monorail
  xTaskCreate(TaskTrainA, "TrainA", 512, NULL, 3, NULL);             // tâche train A (séquences)
  xTaskCreate(TaskTrainB, "TrainB", 512, NULL, 3, NULL);             // tâche train B (séquences)

  vTaskStartScheduler();
}

void loop() {

}


void TaskMonorailFSM(void *pvParameters) {
  (void) pvParameters;
  

  for (;;) {
    int val_FeuB_rouge = digitalRead(FeuB_entre_rouge);
    int val_FeuB_vert  = digitalRead(FeuB_entre_vert);
    int val_FeuA_vert  = digitalRead(FeuA_entre_vert);
    int val_FeuA_rouge = digitalRead(FeuA_entre_rouge);

    digitalWrite(FeuB_sortie_rouge, val_FeuB_rouge);
    digitalWrite(FeuB_sortie_vert,  val_FeuB_vert);
    digitalWrite(FeuA_sortie_rouge, val_FeuA_rouge);
    digitalWrite(FeuA_sortie_vert,  val_FeuA_vert);

    FeuB_avance = (val_FeuB_rouge == LOW && val_FeuB_vert == HIGH);
    FeuB_stop   = !FeuB_avance;

    FeuA_avance = (val_FeuA_rouge == LOW && val_FeuA_vert == HIGH);
    FeuA_stop   = !FeuA_avance;

    // if ((val_FeuB_rouge == LOW) && (val_FeuB_vert == HIGH)) {
    // FeuB_avance = true;
    // FeuB_stop = false;
    // }
    // else {
    //   FeuB_avance = false;
    //   FeuB_stop = true;
    // }
    // if ((val_FeuA_rouge == LOW) && (val_FeuA_vert == HIGH)){
    //   FeuA_avance = true;
    //   FeuA_stop = false;
    // }
    // else {
    //   FeuA_avance = false;
    //   FeuA_stop = true;}

    // DEBUG
    // Serial.print("[FEUX] A_R=");
    // Serial.print(val_FeuA_rouge);
    // Serial.print(" A_V=");
    // Serial.print(val_FeuA_vert);
    // Serial.print(" => FeuA_avance=");
    // Serial.print(FeuA_avance);

    // Serial.print(" | B_R=");
    // Serial.print(val_FeuB_rouge);
    // Serial.print(" B_V=");
    // Serial.print(val_FeuB_vert);
    // Serial.print(" => FeuB_avance=");
    // Serial.println(FeuB_avance);

    // vTaskDelay(pdMS_TO_TICKS(500));
  
    bool x1 = digitalRead(X1_PIN) ;//== LOW;
    bool x2 = digitalRead(X2_PIN) ;//== LOW;
    bool x3 = digitalRead(X3_PIN) ;//== LOW;

    bool x2_etu = digitalRead(X2_ETU) ;//== LOW;
    bool x3_etu = digitalRead(X3_ETU) ;//== LOW;

    digitalWrite(X1_OUT,x1);
    digitalWrite(X2_OUT,x2_etu);
    digitalWrite(X3_OUT,x3_etu);

    if (x1){
      X1_pressed = true;
      Serial.println("X1 touche");
    }
    if (x2){
      X2_pressed = true;
      Serial.println("X2 touche");
    }
    if (x3){
      X3_pressed = true;
      Serial.println("X3 touche");
    }
    

    // Fin-de-course : un train est positionné si l'un des deux contacts est actif
    bool authA_pos = (digitalRead(FCA_DECH_PIN) == LOW || digitalRead(FCA_PROD_PIN) == LOW);
    bool authB_pos = (digitalRead(FCB_DECH_PIN) == LOW || digitalRead(FCB_PROD_PIN) == LOW);

    // Boutons start (doivent être pressés après fin de course)
    bool startA = (digitalRead(BTN_START_A) == LOW);
    bool startB = (digitalRead(BTN_START_B) == LOW);

    // Serial.print("[FSM] State=");
    // Serial.print(stateMono);
    // Serial.print(" A_running=");
    // Serial.print(trainARunning);
    // Serial.print(" B_running=");
    // Serial.println(trainBRunning);

    // Serial.print("  FCA=");
    // Serial.print(authA_pos);
    // Serial.print("  START_A=");
    // Serial.print(startA);

    // Serial.print("  FCB=");
    // Serial.print(authB_pos);
    // Serial.print("  START_B=");
    // Serial.print(startB);

    // Serial.print("  FeuA_OK=");
    // Serial.print(FeuA_avance);
    // Serial.print("  FeuB_OK=");
    // Serial.println(FeuB_avance);


    // Serial.println("[FSM] Q0 - Attente conditions de départ");

    if (digitalRead(FCA_DECH_PIN) == LOW) {
      FCA_decharg_pressed = true;
      FCA_prod_pressed = false;
      aiguillage1B();
      Serial.println("DechargeA touche");}
    if (digitalRead(FCA_PROD_PIN) == LOW){
      FCA_prod_pressed   = true;
      FCA_decharg_pressed = false;
      aiguillage2A();
      Serial.println("ProdA touche");
    } 
    if (digitalRead(FCB_DECH_PIN) == LOW){
      FCB_decharg_pressed = true;
      FCB_prod_pressed = false;
      aiguillage1B();
      Serial.println("DechargB touche");
    } 
    if (digitalRead(FCB_PROD_PIN) == LOW){
      FCB_prod_pressed   = true;
      FCB_decharg_pressed = false;
      aiguillage2A();
      Serial.println("ProdB touche");
    }

    // Train A : si un des deux fins de course a été pressé + bouton marche A
    if ((FCA_decharg_pressed || FCA_prod_pressed) && startA && !Train_A_demarre){
      Serial.println("[FSM] Train A prêt -> Démarrage !");
      cmdStartTrainA = true;
      if (FCA_prod_pressed){
        X3_pressed = false;
      }
      if (FCA_decharg_pressed){
        X2_pressed = false;
      }
      TrainAState = Q0;
      Train_A_demarre = true;
    }

    // Train B : idem
    if ((FCB_decharg_pressed || FCB_prod_pressed) && startB && !Train_B_demarre){
      Serial.println("[FSM] Train B prêt -> Démarrage !");
      cmdStartTrainB = true;
      TrainBState = Q0;
      Train_B_demarre = true;
      if (FCB_prod_pressed){
        X3_pressed = false;
      }
      if (FCB_decharg_pressed){
        X2_pressed = false;
      }
    }

    switch(TrainAState){
      case Q0:
        // Serial.println("Q0");
        if (FCA_decharg_pressed){
          dirTrainA = DECHARG_PROD;
          // FCA_decharg_pressed = false;
          }
        // if (dirTrainA == DECHARG_PROD){
        if (FCA_decharg_pressed){
          if (X2_pressed){
           if (FeuA_avance && trainARunning){
            Serial.println("passage Q1A ================================================================================");
            X3_pressed = false;
            Serial.println(cmdStartTrainA);
            Serial.println(trainARunning);
            TrainAState = Q1;
            cmdStartTrainA = true;
            cmdStopTrainA = false;
            
          }
          else if (!FeuA_avance && trainARunning){
            cmdStopTrainA = true;
            cmdStartTrainA = false;
            TA_Decharg_Prod = true;
            
          }
          else if (FeuA_avance && !trainARunning){
            Serial.println("Arret FEUA TRAIN A ===================================================================");
            cmdStopTrainA = false;
            cmdStartTrainA = !cmdStopTrainA;
          }
        }
        }
        else{
          if(FCA_prod_pressed){
            dirTrainA = PROD_DECHARG;
            // FCA_prod_pressed = false;
            } 
          // if (dirTrainA == PROD_DECHARG){
          if (FCA_prod_pressed){
            if (X3_pressed){
            if (FeuB_avance && trainARunning){
              X1_pressed = false;
              // FCA_prod_pressed;
              cmdStartTrainA = true;
              cmdStopTrainA = false;
              
              TrainAState = Q1;}
            else if (!FeuB_avance && trainARunning){
              cmdStopTrainA = true;
              cmdStartTrainA = false;
              TA_Prod_Decharg = true;
            
            }
            else if (FeuB_avance && !trainARunning){
                cmdStopTrainA = false;
                cmdStartTrainA = true;
              }
            }
          }
        }
        break;
      case Q1:
        Serial.println("Q1A");
        Serial.println(cmdStartTrainA);
        Serial.println(trainARunning);
        
        // if ((dirTrainA == PROD_DECHARG) && X1_pressed){
        if (dirTrainA == PROD_DECHARG){
          aiguillage1A();
          X3_pressed = false;
          if (FCA_decharg_pressed){
            cmdStopTrainA = true;
            cmdStartTrainA = false;
            TrainAState = Q2;
            Train_A_demarre = false;
            TA_Prod_Decharg = false;
            // X3_pressed = false;
            X1_pressed = false;
            aiguillage2A();
            // X2_pressed = false;
          }
        }
        // if ((dirTrainA == DECHARG_PROD) && X3_pressed){
        if (dirTrainA == DECHARG_PROD){
          aiguillage2B();
          X1_pressed = false;
          X2_pressed = false;
          if (FCA_prod_pressed){
            cmdStopTrainA = true;
            cmdStartTrainA = false;
            TrainAState = Q2;
            Train_A_demarre = false;
            TA_Decharg_Prod = false;
            X1_pressed = false;
            aiguillage1B();
            // X2_pressed = false;
            // X3_pressed = false;
            digitalWrite(dtA,HIGH);
            Serial.println(dtA);
            vTaskDelay(pdMS_TO_TICKS(2000));
            digitalWrite(dtA,LOW);
            Serial.println(dtA);
            
          }
        }
        break;
      case Q2 :
        // Serial.println("Q2A");
        break;
    }

    switch(TrainBState){
      case Q0:
        // Serial.println("Q0");
        if (FCB_decharg_pressed){
          dirTrainB = DECHARG_PROD;
          // FCB_decharg_pressed = false;
          }
        // if (dirTrainB == DECHARG_PROD){
        if (FCB_decharg_pressed){
          if (X2_pressed){
           if (FeuA_avance && trainBRunning){
            X3_pressed = false;
            cmdStartTrainB = true;
            cmdStopTrainB = false;
            TrainBState = Q1;
          }
          else if (!FeuA_avance && trainBRunning){
            cmdStopTrainB = true;
            cmdStartTrainB = false;
            TB_Decharg_Prod = true;
            Serial.println("FEUA ROUGE TRAIN B STOP");
          }
          else if (FeuA_avance && !trainBRunning){
            cmdStopTrainB = false;
            cmdStartTrainB = true;
            Serial.println("FEUA VERT RE AVANCE TRAIN B");
          }
        }
        }
        else{
          if(FCB_prod_pressed){
            dirTrainB = PROD_DECHARG;
            // FCB_prod_pressed = false;
            } 
          // if (dirTrainB == PROD_DECHARG){
          if (FCB_prod_pressed){
            if (X3_pressed){
            if (FeuB_avance && trainBRunning){
              X1_pressed = false;
              // FCB_prod_pressed;
              cmdStartTrainB = true;
              cmdStopTrainB = false;
              TrainBState = Q1;
              }
            else if (!FeuB_avance && trainBRunning){
              cmdStopTrainB = true;
              cmdStartTrainB = false;
              TB_Prod_Decharg = true;
              Serial.println("FEUB ROUGE STOP TRAIN B");
            }
            else if (FeuB_avance && !trainBRunning){
                cmdStopTrainB = false;
                cmdStartTrainB = !cmdStopTrainB;
                Serial.println("FEUB VERT RE AVANCE TRAIN B");
              }
            }
          }
        }
        break;
      case Q1:
        Serial.println("Q1B");
        // if ((dirTrainB == PROD_DECHARG) && X1_pressed){
        if (dirTrainB == PROD_DECHARG){
          aiguillage1A();
          X3_pressed = false;
          if (FCB_decharg_pressed){
            cmdStopTrainB = true;
            cmdStartTrainB = false;
            TrainBState = Q2;
            Train_B_demarre = false;
            TB_Decharg_Prod = false;
            // X3_pressed = false;
            X1_pressed = false;
            aiguillage2A();
            // X2_pressed = false;
          }
        }
        // if ((dirTrainB == DECHARG_PROD) && X3_pressed){
        if (dirTrainB == DECHARG_PROD){
          aiguillage2B();
          X1_pressed = false;
          X2_pressed = false;
          if (FCB_prod_pressed){
            cmdStopTrainB = true;
            cmdStartTrainB = false;
            TrainBState = Q2;
            Train_B_demarre = false;
            TB_Prod_Decharg = false;
            // X3_pressed = false;
            X1_pressed = false;
            // X2_pressed = false;
            aiguillage1B();
            digitalWrite(dtB,HIGH);
            Serial.println(dtB);
            vTaskDelay(pdMS_TO_TICKS(2000));
            digitalWrite(dtB,LOW);
            Serial.println(dtB);

          }
        }
        break;
      case Q2 :
        // Serial.println("Q2B");
        break;
    }

    // Serial.print("[FSM] State=");
    // Serial.print(stateMono);
    // Serial.print(" A_running=");
    // Serial.print(trainARunning);
    // Serial.print(" B_running=");
    // Serial.println(trainBRunning);

    // lecture entrés debug
    // authA_pos = (digitalRead(FCA_DECH_PIN)==LOW || digitalRead(FCA_PROD_PIN)==LOW);
    // authB_pos = (digitalRead(FCB_DECH_PIN)==LOW || digitalRead(FCB_PROD_PIN)==LOW);

    // startA = digitalRead(BTN_START_A)==LOW;
    // startB = digitalRead(BTN_START_B)==LOW;

    // Serial.print("  FCA=");
    // Serial.print(authA_pos);
    // Serial.print("  START_A=");
    // Serial.print(startA);

    // Serial.print("  FCB=");
    // Serial.print(authB_pos);
    // Serial.print("  START_B=");
    // Serial.print(startB);

    // Serial.print("  FeuA_OK=");
    // Serial.print(FeuA_avance);
    // Serial.print("  FeuB_OK=");
    // Serial.println(FeuB_avance);


    vTaskDelay(pdMS_TO_TICKS(5));
    }
}


// -------------------- TASK: Train A --------------------------
void TaskTrainA(void *pvParameters) {
  (void) pvParameters;

  for (;;) {
    // Démarrage demandé et train à l'arrêt et feu OK
    if (cmdStartTrainA && !trainARunning) {
      Serial.println("[TrainA] Départ demandé !");
      Serial.print("  Direction A = ");
      Serial.println(dirTrainA == DECHARG_PROD ? "DECHARG->PROD" : "PROD->DECHARG");
      cmdStartTrainA = false;
      trainARunning = true;

      // Exécuter la séquence selon la direction
      if (dirTrainA == DECHARG_PROD) {
        Train_A_decharg_prod();
      } else {
        Train_A_prod_decharg();
      }

      // Fin de la séquence
      Serial.println("[TrainA] Séquence terminée.");
      // trainARunning = false;
    }

    // Arrêt demandé
    if (cmdStopTrainA && trainARunning) {
      Serial.println("[TrainA] Arrêt demandé !");
      cmdStopTrainA = false;

      if (dirTrainA == DECHARG_PROD) {
        if (TA_Decharg_Prod){
          vTaskDelay(pdMS_TO_TICKS(T2));
          TA_Decharg_Prod = false;
        }
        Train_A_stop_decharg_prod();

        Serial.println("[TrainA] Inversion direction -> PROD->DECHARG");
      } else {
        if (TA_Prod_Decharg){
          vTaskDelay(pdMS_TO_TICKS(T3));
          TA_Prod_Decharg = false;
        }
        Train_A_stop_prod_decharg();
       
        Serial.println("[TrainA] Inversion direction -> DECHARG->PROD");
      }

      trainARunning = false;
    }

    
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// -------------------- TASK: Train B --------------------------
void TaskTrainB(void *pvParameters) {
  (void) pvParameters;

  for (;;) {
    if (cmdStartTrainB && !trainBRunning) {
      Serial.println("[TrainB] Départ demandé !");
      Serial.print("  Direction B = ");
      Serial.println(dirTrainB == PROD_DECHARG ? "PROD->DECHARG" : "DECHARG->PROD");
      cmdStartTrainB = false;
      trainBRunning = true;

      if (dirTrainB == PROD_DECHARG) {
        Train_B_prod_decharg();
      } else {
        Train_B_decharg_prod();
      }
      Serial.println("[TrainB] Séquence terminée.");
      // trainBRunning = false;
    }

    if (cmdStopTrainB && trainBRunning) {
      Serial.println("[TrainB] Arrêt demandé !");
      cmdStopTrainB = false;

      if (dirTrainB == PROD_DECHARG) {
        if (TB_Prod_Decharg){
          vTaskDelay(pdMS_TO_TICKS(T6));
          TB_Prod_Decharg = false;
        }
        Train_B_stop_prod_decharg();
        
        Serial.println("[TrainB] Inversion direction -> DECHARG->PROD");
      } else {
        if (TB_Decharg_Prod){
          vTaskDelay(pdMS_TO_TICKS(T5));
          TB_Decharg_Prod = false;
        }
        Train_B_stop_decharg_prod();
        
        Serial.println("[TrainB] Inversion direction -> PROD->DECHARG");
      }

      trainBRunning = false;
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

void Train_A_decharg_prod()
{
  Serial.println("sequence avance A decharge prod");
  TA_STOP=0;
  for (int nA=0; nA<=n1; nA++)
  {
    digitalWrite(TA_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
  }
}

void Train_A_prod_decharg()
{
  Serial.println("sequence avance A prod decharg");
  TA_STOP=0;
  for (int nA=0; nA<=n2; nA++)
  {
    digitalWrite(TA_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    digitalWrite(TA_I1, HIGH);
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
  }
}

void Train_A_stop_decharg_prod()
{
  Serial.println("Stop A decharge prod");
  TA_STOP=1;
  for (int nA=0; nA<=n1; nA++)
  {
    digitalWrite(TA_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    digitalWrite(TA_I1, HIGH);
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
  }
}

void Train_A_stop_prod_decharg()
{
  Serial.println("Stop A prod decharg");
  TA_STOP=1;
  for (int nA=0; nA<=n2; nA++)
  {
    digitalWrite(TA_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TA_I1, HIGH);
    digitalWrite(TA_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
  }
  
}

void Train_B_prod_decharg()
{
  Serial.println("sequence prod decharge");
  for (int nB=0; nB<=n3; nB++)
  {
    digitalWrite(TB_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I1, HIGH);
    digitalWrite(TB_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
  }
}

void Train_B_decharg_prod() 
{
  Serial.println("sequence decharg prod");
  for (int nB=0; nB<=n4; nB++)
  {
    digitalWrite(TB_I2, LOW);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I1, LOW);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I2, HIGH);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I1, HIGH);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I2, LOW);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I1, LOW);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I2, HIGH);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I1, HIGH);
    digitalWrite(TB_I1, HIGH);
    digitalWrite(TB_I2, HIGH);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
  }
}

void Train_B_stop_prod_decharg() 
{
  Serial.println("sequence stop prod decharge");
  for (int nB=0; nB<=n3; nB++)
  {
    digitalWrite(TB_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I1, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I2, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I1, LOW);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
    digitalWrite(TB_I1, HIGH);
    digitalWrite(TB_I1, HIGH);
    digitalWrite(TB_I2, HIGH);
    // delay(T1);
    vTaskDelay(pdMS_TO_TICKS(T1));
  }
}

void Train_B_stop_decharg_prod()
{
  Serial.println("sequence stop decharg prod");
  for (int nB=0; nB<=n4; nB++)
  {
    digitalWrite(TB_I1, LOW);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I2, LOW);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I1, HIGH);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I2, HIGH);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I1, LOW);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I2, LOW);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I1, HIGH);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
    digitalWrite(TB_I1, HIGH);
    digitalWrite(TB_I2, HIGH);
    // delay(T4);
    vTaskDelay(pdMS_TO_TICKS(T4));
  }
}

void init_ServoA ()
{
  ServoA.write(0); // demande au servo1 de se déplacer position 0 degré
}
void aiguillage1A () // train prod -> decharg
{
  ServoA.write(62);
}

void aiguillage2A () // train decharg -> prod
{
  ServoA.write(0);
}

// aiguillage droite
void init_ServoB ()
{
  ServoB.write(50); // demande au servo1 de se déplacer position 50 degrés
}
void aiguillage1B ()
{
  ServoB.write(50);
}

void aiguillage2B ()
{
  ServoB.write(0);
}
