/******************* INCLUDES ******************/
/***********************************************/

/******************** General ******************/
#include <gsl/gsl_rng.h>
#include <gsl/gsl_randist.h>
#include <sys/time.h>
#include <iostream>

#include <iomanip>
#include <queue>
#include <string>
#include <math.h>
#include <ctime>
#include <cstdlib> 
#include <cstdio>
#include <unistd.h>
#include <vector>

/******************** Simulator ****************/
/******************** Sensors ******************/
#include "epuckproximitysensor.h"
#include "contactsensor.h"
#include "reallightsensor.h"
#include "realbluelightsensor.h"
#include "realredlightsensor.h"
#include "groundsensor.h"
#include "groundmemorysensor.h"
#include "batterysensor.h"
#include "bluebatterysensor.h"
#include "encodersensor.h"

/******************** Actuators ****************/
#include "wheelsactuator.h"

/******************** Controller **************/
#include "iri2controller.h"


/******************************************************************************/
/******************************************************************************/

extern gsl_rng* rng;
extern long int rngSeed;

const int mapGridX          = 20;
const int mapGridY          = 20;
double    mapLengthX        = 3.0;
double    mapLengthY        = 3.0;
int       robotStartGridX   = 10; 
int       robotStartGridY   = 10;


const   int n=mapGridX; // horizontal size of the map
const   int m=mapGridY; // vertical size size of the map
static  int map[n][m];
static  int onlineMap[n][m];
static  int closed_nodes_map[n][m]; // map of closed (tried-out) nodes
static  int open_nodes_map[n][m]; // map of open (not-yet-tried) nodes
static  int dir_map[n][m]; // map of directions
const   int dir=8; // number of possible directions to go at any position

static int dx[dir]={1, 1, 0, -1, -1, -1, 0, 1};
static int dy[dir]={0, 1, 1, 1, 0, -1, -1, -1};

#define ERROR_DIRECTION 0.05 
#define ERROR_POSITION  0.02
/******************************************************************************/
/******************************************************************************/

using namespace std;
/******************************************************************************/
/******************************************************************************/

#define BEHAVIORS	7

#define AVOID_PRIORITY 		 0
#define RELOADBLUE_PRIORITY 	 1
#define RELOAD_PRIORITY 	 2
#define FORAGE_PRIORITY		 3
#define NAVIGATE_PRIORITY  4
#define GO_GOAL_PRIORITY   5
#define TURN_OFF_PRIORITY  6


/* Threshold to avoid obstacles */
#define PROXIMITY_THRESHOLD 0.6

/* Threshold to rest in the light */
#define LIGHT_THRESHOLD 0.466

/* Threshold to define the battery discharged */
#define BATTERY_THRESHOLD 0.5
#define BATTERYBLUE_THRESHOLD 0.4

/* Threshold to reduce the speed of the robot */
#define NAVIGATE_LIGHT_THRESHOLD 0.9

#define MAX_MAP_SIZE 20

#define SPEED 450

#define NO_OBSTACLE 0
#define OBSTACLE    1
#define START       2
#define PATH        3
#define END         4
#define NEST        5
#define PREY        6
/******************************************************************************/
/******************************************************************************/

class Node {
public:
    int xPos, yPos;
    Node *parent;

    Node(int x, int y, Node *p) : xPos(x), yPos(y), parent(p) {}
};

/******************************************************************************/
/******************************************************************************/
CIri2Controller::CIri2Controller (const char* pch_name, CEpuck* pc_epuck, int n_write_to_file) : CController (pch_name, pc_epuck)

{
	m_nWriteToFile = n_write_to_file;
	
	/* Set epuck */
	m_pcEpuck = pc_epuck;
	/* Set Wheels */
	m_acWheels = (CWheelsActuator*) m_pcEpuck->GetActuator(ACTUATOR_WHEELS);
	/* Set Prox Sensor */
	m_seProx = (CEpuckProximitySensor*) m_pcEpuck->GetSensor(SENSOR_PROXIMITY);
	/* Set light Sensor */
	m_seLight = (CRealLightSensor*) m_pcEpuck->GetSensor(SENSOR_REAL_LIGHT);
	m_seBlueLight = (CRealBlueLightSensor*) m_pcEpuck->GetSensor(SENSOR_REAL_BLUE_LIGHT);
	m_seRedLight = (CRealRedLightSensor*) m_pcEpuck->GetSensor(SENSOR_REAL_RED_LIGHT);
	/* Set contact Sensor */
	m_seContact = (CContactSensor*) m_pcEpuck->GetSensor (SENSOR_CONTACT);
	/* Set ground Sensor */
	m_seGround = (CGroundSensor*) m_pcEpuck->GetSensor (SENSOR_GROUND);
	/* Set ground memory Sensor */
	m_seGroundMemory = (CGroundMemorySensor*) m_pcEpuck->GetSensor (SENSOR_GROUND_MEMORY);
	/* Set battery Sensor */
	m_seBattery = (CBatterySensor*) m_pcEpuck->GetSensor (SENSOR_BATTERY);
	m_seBlueBattery = (CBlueBatterySensor*) m_pcEpuck->GetSensor (SENSOR_BLUE_BATTERY);
	/* Set encoder Sensor */
	m_seEncoder = (CEncoderSensor*) m_pcEpuck->GetSensor (SENSOR_ENCODER);
  m_seEncoder->InitEncoderSensor(m_pcEpuck);

	
	/* Initialize Motor Variables */
	m_fLeftSpeed  = 0.0;
	m_fRightSpeed = 0.0;

  /* Initialize Inhibitors */
  fBattToForageInhibitor = 1.0;
  fGoalToForageInhibitor = 1.0;
  fBLueBattToBattInhibitor = 1.0;
  fBlueBattToForageInhibitor = 1.0;
  
  /* Initialize Activation Table */
	m_fActivationTable = new double* [BEHAVIORS];
	for ( int i = 0 ; i < BEHAVIORS ; i++ )
	{
		m_fActivationTable[i] = new double[3];
	}
  
  /* Odometry */
  m_nState              = 0;
  m_nPathPlanningStops  = 0;
  m_fOrientation        = 0.0;
  m_vPosition.x         = 0.0;
  m_vPosition.y         = 0.0;

  /* Set Actual Position to robot Start Grid */
  m_nRobotActualGridX = robotStartGridX;
  m_nRobotActualGridY = robotStartGridY;

  /* Init onlineMap */
  for ( int y = 0 ; y < m ; y++ )
    for ( int x = 0 ; x < n ; x++ )
      onlineMap[x][y] = OBSTACLE;

  /* Initialize status of foraging */
  m_nForageStatus = 0;

  /* Initialize Nest/Prey variables */
  m_nNestGridX  = 0;
  m_nNestGridY  = 0;
  m_nPreyGridX  = 0;
  m_nPreyGridY  = 0;
  m_nPreyFound  = 0;
  m_nNestFound  = 0;

  /* Initialize PAthPlanning Flag*/
  m_nPathPlanningDone = 0;
}

/******************************************************************************/
/******************************************************************************/

CIri2Controller::~CIri2Controller()
{
	for ( int i = 0 ; i < BEHAVIORS ; i++ )
	{
		delete [] m_fActivationTable;
	}
}


/******************************************************************************/
/******************************************************************************/

void CIri2Controller::SimulationStep(unsigned n_step_number, double f_time, double f_step_interval)
{

    /* Leer Sensores de Contacto */
    double* contact = m_seContact->GetSensorReading(m_pcEpuck);
    /* Leer Sensores de Proximidad */
    double* prox = m_seProx->GetSensorReading(m_pcEpuck);
    /* Leer Sensores de Luz */
    double* light = m_seLight->GetSensorReading(m_pcEpuck);
    double* bluelight = m_seBlueLight->GetSensorReading(m_pcEpuck);
    double* redlight = m_seRedLight->GetSensorReading(m_pcEpuck);
    /* Leer Battery Sensores de Suelo Memory */
    double* battery = m_seBattery->GetSensorReading(m_pcEpuck);
    double* bluebattery = m_seBlueBattery->GetSensorReading(m_pcEpuck);
    /* Leer Sensores de Suelo */
    double* ground = m_seGround->GetSensorReading(m_pcEpuck);
    /* Leer Sensores de Suelo Memory */
    double* groundMemory = m_seGroundMemory->GetSensorReading(m_pcEpuck);
    /* Leer Encoder */
    double* encoder = m_seEncoder->GetSensorReading(m_pcEpuck);


	/* Move time to global variable, so it can be used by the bahaviors to write to files*/
	m_fTime = f_time;

	/* Execute the levels of competence */
	ExecuteBehaviors();

	/* Execute Coordinator */
	Coordinator();

	/* Set Speed to wheels */
  m_acWheels->SetSpeed(m_fLeftSpeed, m_fRightSpeed);
  
  printf("GROUND: ");
    for ( int i = 0 ; i < m_seGround->GetNumberOfInputs() ; i ++ )
    {
        printf("%1.3f ", ground[i]);
    }
    printf("\n");

    printf("BATTERY: ");
    for ( int i = 0 ; i < m_seBattery->GetNumberOfInputs() ; i ++ )
    {
        printf("%1.3f ", battery[i]);
    }
    printf("\n");
    
    printf("BLUE BATTERY: ");
	for ( int i = 0 ; i < m_seBlueBattery->GetNumberOfInputs() ; i ++ )
	{
		printf("%1.3f ", bluebattery[i]);
	}
	printf("\n");


	if (m_nWriteToFile ) 
	{
	/* INIT: WRITE TO FILES */
	/* Write robot position and orientation */
		FILE* filePosition = fopen("outputFiles/robotPosition", "a");
		fprintf(filePosition,"%2.4f %2.4f %2.4f %2.4f\n", m_fTime, m_pcEpuck->GetPosition().x, m_pcEpuck->GetPosition().y, m_pcEpuck->GetRotation());
		fclose(filePosition);

		/* Write robot wheels speed */
		FILE* fileWheels = fopen("outputFiles/robotWheels", "a");
		fprintf(fileWheels,"%2.4f %2.4f %2.4f \n", m_fTime, m_fLeftSpeed, m_fRightSpeed);
		fclose(fileWheels);
		/* END WRITE TO FILES */
	}


}

/******************************************************************************/
/******************************************************************************/

void CIri2Controller::ExecuteBehaviors ( void )
{
	for ( int i = 0 ; i < BEHAVIORS ; i++ )
	{
		m_fActivationTable[i][3] = 0.0;
	}

	/* Release Inhibitors */
	fBattToForageInhibitor = 1.0;
	fGoalToForageInhibitor = 1.0;
	fBlueBattToForageInhibitor = 1.0;
	
	/* Set Leds to BLACK*/
	m_pcEpuck->SetAllColoredLeds(	LED_COLOR_BLACK);

  /* Execute Behaviors */
	ObstacleAvoidance ( AVOID_PRIORITY );
	GoLoad            ( RELOAD_PRIORITY );
	GoLoadBlue        ( RELOADBLUE_PRIORITY );

  ComputeActualCell ( GO_GOAL_PRIORITY );
  PathPlanning      ( GO_GOAL_PRIORITY );
  GoGoal            ( GO_GOAL_PRIORITY );
	
  Forage            ( FORAGE_PRIORITY );
	Navigate          ( NAVIGATE_PRIORITY );
	TurnOff( TURN_OFF_PRIORITY );
}

/******************************************************************************/
/******************************************************************************/

void CIri2Controller::Coordinator ( void )
{
  /* Create counter for behaviors */ 
	int       nBehavior;
  /* Create angle of movement */
  double    fAngle = 0.0;
  /* Create vector of movement */
  dVector2  vAngle;
  vAngle.x = 0.0;
  vAngle.y = 0.0;

  /* For every Behavior */
	for ( nBehavior = 0 ; nBehavior < BEHAVIORS ; nBehavior++ )
	{
    /* If behavior is active */
		if ( m_fActivationTable[nBehavior][3] == 1.0 )
		{
      /* DEBUG */
      printf("Behavior %d: %2f\n", nBehavior, m_fActivationTable[nBehavior][0]);
      /* DEBUG */
      vAngle.x += m_fActivationTable[nBehavior][1] * cos(m_fActivationTable[nBehavior][0]);
      vAngle.y += m_fActivationTable[nBehavior][1] * sin(m_fActivationTable[nBehavior][0]);
		}
	}

  /* Calc angle of movement */
  fAngle = atan2(vAngle.y, vAngle.x);
  
  /* Normalize fAngle */
  while ( fAngle > M_PI ) fAngle -= 2 * M_PI;
	while ( fAngle < -M_PI ) fAngle += 2 * M_PI;
 
  /* Based on the angle, calc wheels movements */
  double fCLinear = 1.0;
  double fCAngular = 1.0;
  double fC1 = SPEED / M_PI;

  /* Calc Linear Speed */
  double fVLinear = SPEED * fCLinear * ( cos ( fAngle / 2) );

  /*Calc Angular Speed */
  double fVAngular = fAngle;

  m_fLeftSpeed  = fVLinear - fC1 * fVAngular;
  m_fRightSpeed = fVLinear + fC1 * fVAngular;
  

  if (m_nWriteToFile ) 
	{
		/* INIT: WRITE TO FILES */
		/* Write coordinator ouputs */
		FILE* fileOutput = fopen("outputFiles/coordinatorOutput", "a");
		fprintf(fileOutput,"%2.4f %d %2.4f %2.4f \n", m_fTime, nBehavior, m_fLeftSpeed, m_fRightSpeed);
		fclose(fileOutput);
		/* END WRITE TO FILES */
	}
}

/******************************************************************************/
/******************************************************************************/

void CIri2Controller::ObstacleAvoidance ( unsigned int un_priority )
{
	/* Leer Sensores de Proximidad */
	double* prox = m_seProx->GetSensorReading(m_pcEpuck);

	double fMaxProx = 0.0;
	const double* proxDirections = m_seProx->GetSensorDirections();

	dVector2 vRepelent;
	vRepelent.x = 0.0;
	vRepelent.y = 0.0;

	/* Calc vector Sum */
	for ( int i = 0 ; i < m_seProx->GetNumberOfInputs() ; i ++ )
	{
		vRepelent.x += prox[i] * cos ( proxDirections[i] );
		vRepelent.y += prox[i] * sin ( proxDirections[i] );

		if ( prox[i] > fMaxProx )
			fMaxProx = prox[i];
	}
	
	/* Calc pointing angle */
	float fRepelent = atan2(vRepelent.y, vRepelent.x);
	/* Create repelent angle */
	fRepelent -= M_PI;
	/* Normalize angle */
	while ( fRepelent > M_PI ) fRepelent -= 2 * M_PI;
	while ( fRepelent < -M_PI ) fRepelent += 2 * M_PI;

  m_fActivationTable[un_priority][0] = fRepelent;
  m_fActivationTable[un_priority][1] = 1.0; //fMaxProx;

	/* If above a threshold */
	if ( fMaxProx > PROXIMITY_THRESHOLD )
	{
		/* Set Leds to GREEN */
		m_pcEpuck->SetAllColoredLeds(	LED_COLOR_GREEN);
    /* Mark Behavior as active */
    m_fActivationTable[un_priority][3] = 1.0;
	}
	
	if (m_nWriteToFile ) 
	{
		/* INIT WRITE TO FILE */
		/* Write level of competence ouputs */
		FILE* fileOutput = fopen("outputFiles/avoidOutput", "a");
		fprintf(fileOutput, "%2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f ", m_fTime, prox[0], prox[1], prox[2], prox[3], prox[4], prox[5], prox[6], prox[7], fMaxProx, fRepelent);
		fprintf(fileOutput, "%2.4f %2.4f %2.4f\n",m_fActivationTable[un_priority][3], m_fActivationTable[un_priority][0], m_fActivationTable[un_priority][2]);
		fclose(fileOutput);
		/* END WRITE TO FILE */
	}
	
}

/******************************************************************************/
/******************************************************************************/

void CIri2Controller::Navigate ( unsigned int un_priority )
{
  /* Direction Angle 0.0 and always active. We set its vector intensity to 0.5 if used */
	m_fActivationTable[un_priority][0] = 0.0;
	m_fActivationTable[un_priority][1] = 0.1;
	m_fActivationTable[un_priority][3] = 1.0;

	if (m_nWriteToFile ) 
	{
		/* INIT: WRITE TO FILES */
		/* Write level of competence ouputs */
		FILE* fileOutput = fopen("outputFiles/navigateOutput", "a");
		fprintf(fileOutput,"%2.4f %2.4f %2.4f %2.4f \n", m_fTime, m_fActivationTable[un_priority][3], m_fActivationTable[un_priority][0], m_fActivationTable[un_priority][1]);
		fclose(fileOutput);
		/* END WRITE TO FILES */
	}

}
		
/******************************************************************************/
/******************************************************************************/

void CIri2Controller::GoLoad ( unsigned int un_priority )
{
	/* Leer Battery Sensores */
	double* battery = m_seBattery->GetSensorReading(m_pcEpuck);

	/* Leer Sensores de Luz */
	double* light = m_seLight->GetSensorReading(m_pcEpuck);

	double fMaxLight = 0.0;
	const double* lightDirections = m_seLight->GetSensorDirections();

  /* We call vRepelent to go similar to Obstacle Avoidance, although it is an aproaching vector */
	dVector2 vRepelent;
	vRepelent.x = 0.0;
	vRepelent.y = 0.0;
	
	if(fBLueBattToBattInhibitor = 1.0){
	

	/* Calc vector Sum */
	for ( int i = 0 ; i < m_seProx->GetNumberOfInputs() ; i ++ )
	{
		vRepelent.x += light[i] * cos ( lightDirections[i] );
		vRepelent.y += light[i] * sin ( lightDirections[i] );

		if ( light[i] > fMaxLight )
			fMaxLight = light[i];
	}
	
	/* Calc pointing angle */
	float fRepelent = atan2(vRepelent.y, vRepelent.x);
	
  /* Normalize angle */
	while ( fRepelent > M_PI ) fRepelent -= 2 * M_PI;
	while ( fRepelent < -M_PI ) fRepelent += 2 * M_PI;

  m_fActivationTable[un_priority][0] = fRepelent;
  m_fActivationTable[un_priority][1] = fMaxLight;

	/* If battery below a BATTERY_THRESHOLD */
	if ( battery[0] < BATTERY_THRESHOLD )
	{
    /* Inibit Forage */
		fBattToForageInhibitor = 0.0;
		/* Set Leds to RED */
		m_pcEpuck->SetAllColoredLeds(	LED_COLOR_RED);
		
    /* Mark behavior as active */
    m_fActivationTable[un_priority][3] = 1.0;
    if (battery[0] < LIGHT_THRESHOLD) {
	sleep(500);
	}
	}
	}	
	
	
	if (m_nWriteToFile ) 
	{
		/* INIT WRITE TO FILE */
		FILE* fileOutput = fopen("outputFiles/batteryOutput", "a");
		fprintf(fileOutput, "%2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f ", m_fTime, battery[0], light[0], light[1], light[2], light[3], light[4], light[5], light[6], light[7]);
		fprintf(fileOutput, "%2.4f %2.4f %2.4f\n",m_fActivationTable[un_priority][2], m_fActivationTable[un_priority][0], m_fActivationTable[un_priority][1]);
		fclose(fileOutput);
		/* END WRITE TO FILE */
	}
}

void CIri2Controller::GoLoadBlue ( unsigned int un_priority )
{
	/* Leer Battery Sensores */
	double* battery = m_seBlueBattery->GetSensorReading(m_pcEpuck);

	/* Leer Sensores de Luz */
	double* light = m_seBlueLight->GetSensorReading(m_pcEpuck);

	double fMaxLight = 0.0;
	const double* lightDirections = m_seBlueLight->GetSensorDirections();

  /* We call vRepelent to go similar to Obstacle Avoidance, although it is an aproaching vector */
	dVector2 vRepelent;
	vRepelent.x = 0.0;
	vRepelent.y = 0.0;

	/* Calc vector Sum */
	for ( int i = 0 ; i < m_seProx->GetNumberOfInputs() ; i ++ )
	{
		vRepelent.x += light[i] * cos ( lightDirections[i] );
		vRepelent.y += light[i] * sin ( lightDirections[i] );

		if ( light[i] > fMaxLight )
			fMaxLight = light[i];
	}
	
	/* Calc pointing angle */
	float fRepelent = atan2(vRepelent.y, vRepelent.x);
	
  /* Normalize angle */
	while ( fRepelent > M_PI ) fRepelent -= 2 * M_PI;
	while ( fRepelent < -M_PI ) fRepelent += 2 * M_PI;

  m_fActivationTable[un_priority][0] = fRepelent;
  m_fActivationTable[un_priority][1] = fMaxLight;

	/* If battery below a BATTERY_THRESHOLD */
	if ( battery[0] < BATTERYBLUE_THRESHOLD )
	{
    /* Inibit Forage */
		fBlueBattToForageInhibitor= 0.0;
		fBLueBattToBattInhibitor = 0.0;
		
		/* Set Leds to RED */
		m_pcEpuck->SetAllColoredLeds(	LED_COLOR_BLUE);
		
    /* Mark behavior as active */
    m_fActivationTable[un_priority][3] = 1.0;
    
	}	
	
	
	if (m_nWriteToFile ) 
	{
		/* INIT WRITE TO FILE */
		FILE* fileOutput = fopen("outputFiles/batteryOutput", "a");
		fprintf(fileOutput, "%2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f ", m_fTime, battery[0], light[0], light[1], light[2], light[3], light[4], light[5], light[6], light[7]);
		fprintf(fileOutput, "%2.4f %2.4f %2.4f\n",m_fActivationTable[un_priority][2], m_fActivationTable[un_priority][0], m_fActivationTable[un_priority][1]);
		fclose(fileOutput);
		/* END WRITE TO FILE */
	}
}

/******************************************************************************/
/******************************************************************************/

void CIri2Controller::sleep (unsigned long milliseconds )
{
    usleep(milliseconds * 1000);
}

void CIri2Controller::TurnOff ( unsigned int un_priority ){

    double* light = m_seRedLight->GetSensorReading(m_pcEpuck);
    
    // Calcular la intensidad total de la luz roja
    double totalLight = light[0] + light[1] + light[2] + light[3]+ light[4]+ light[5]+ light[6]+ light[7];

    // Definir el umbral de intensidad para apagar la luz roja
    double thresholdup = 1;
    double thresholdown = 0.4;
    
    
    /* Si la intensidad supera el umbral, apaga la luz roja*/
    if (totalLight >= thresholdup && totalLight >= thresholdown ) {
        m_seRedLight->SwitchNearestLight(0); // Apagar la luz roja
    } else {
        // Si la intensidad es baja, enciende la luz roja
        m_seRedLight->SwitchNearestLight(1); // Encender la luz roja
    }
}

void CIri2Controller::Forage ( unsigned int un_priority )
{
	/* Leer Sensores de Suelo Memory */
	double* groundMemory = m_seGroundMemory->GetSensorReading(m_pcEpuck);
	double* ground = m_seGround->GetSensorReading(m_pcEpuck);
	
	/* Leer Sensores de Luz */
	double* light = m_seLight->GetSensorReading(m_pcEpuck);
	
	double fMaxLight = 0.0;
	const double* lightDirections = m_seLight->GetSensorDirections();

  /* We call vRepelent to go similar to Obstacle Avoidance, although it is an aproaching vector */
	dVector2 vRepelent;
	vRepelent.x = 0.0;
	vRepelent.y = 0.0;

	/* Calc vector Sum */
	for ( int i = 0 ; i < m_seProx->GetNumberOfInputs() ; i ++ )
	{
		vRepelent.x += light[i] * cos ( lightDirections[i] );
		vRepelent.y += light[i] * sin ( lightDirections[i] );

		if ( light[i] > fMaxLight )
			fMaxLight = light[i];
	}
	
	/* Calc pointing angle */
	float fRepelent = atan2(vRepelent.y, vRepelent.x);
	/* Create repelent angle */
	fRepelent -= M_PI;
	
  /* Normalize angle */
	while ( fRepelent > M_PI ) fRepelent -= 2 * M_PI;
	while ( fRepelent < -M_PI ) fRepelent += 2 * M_PI;

  m_fActivationTable[un_priority][0] = fRepelent;
  m_fActivationTable[un_priority][1] = 1 - fMaxLight;
  
  /* If with a virtual puck */
	if ( ( groundMemory[0] * fBattToForageInhibitor * fGoalToForageInhibitor *fBlueBattToForageInhibitor) == 1.0 )
	{
		/* Set Leds to YELLOW */
		m_pcEpuck->SetAllColoredLeds(	LED_COLOR_YELLOW);
    /* Mark Behavior as active */
    m_fActivationTable[un_priority][3] = 1.0;
		
	}
	 if(m_nForageStatus == 1 && ground[0]== 0.5){
	 m_pcEpuck->SetAllColoredLeds(LED_COLOR_WHITE);
	 
	double m_fLeftSpeed = -1.0; // Velocidad negativa para hacer girar hacia la izquierda
    	double m_fRightSpeed = 1.0; // Velocidad positiva para hacer girar hacia la derecha
    	m_acWheels->SetSpeed(m_fLeftSpeed, m_fRightSpeed);

    	sleep(50); // Espera en milisegundos
    	
	 }
    
	if (m_nWriteToFile ) 
	{
		/* INIT WRITE TO FILE */
		FILE* fileOutput = fopen("outputFiles/forageOutput", "a");
		fprintf(fileOutput, "%2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f %2.4f ", m_fTime, fBattToForageInhibitor, groundMemory[0], light[0], light[1], light[2], light[3], light[4], light[5], light[6], light[7]);
		fprintf(fileOutput, "%2.4f %2.4f %2.4f\n",m_fActivationTable[un_priority][2], m_fActivationTable[un_priority][0], m_fActivationTable[un_priority][1]);
		fclose(fileOutput);
		/* END WRITE TO FILE */
	}
  
}

/******************************************************************************/
/******************************************************************************/

void CIri2Controller::ComputeActualCell ( unsigned int un_priority )
{
	/* Leer Encoder */
  double* encoder = m_seEncoder->GetSensorReading(m_pcEpuck);
	/* Leer Sensores de Suelo Memory */
  double* groundMemory = m_seGroundMemory->GetSensorReading(m_pcEpuck);
 double* ground = m_seGround->GetSensorReading(m_pcEpuck);
  
 CalcPositionAndOrientation (encoder);

  /* Calc increment of position, correlating grid and metrics */
  double fXmov = mapLengthX/((double)mapGridX);
  double fYmov = mapLengthY/((double)mapGridY);
  
  /* Compute X grid */
  double tmp = m_vPosition.x;
  tmp += robotStartGridX * fXmov + 0.5*fXmov;
  m_nRobotActualGridX = (int) (tmp/fXmov);
  
  /* Compute Y grid */
  tmp = -m_vPosition.y;
  tmp += robotStartGridY * fYmov + 0.5*fYmov;
  m_nRobotActualGridY = (int) (tmp/fYmov);
  
  /* Update no-obstacles on map */
  if (  onlineMap[m_nRobotActualGridX][m_nRobotActualGridY] != NEST &&
        onlineMap[m_nRobotActualGridX][m_nRobotActualGridY] != PREY )
    onlineMap[m_nRobotActualGridX][m_nRobotActualGridY] = NO_OBSTACLE;
 
  /* If looking for nest and arrived to nest */
  if ( m_nForageStatus == 1 && groundMemory[0] == 0)
  {
    /* update forage status */
    m_nForageStatus = 0;
    /* Asumme Path Planning is done */
    m_nPathPlanningDone = 0;
    /* Restart PathPlanning state */
    m_nState = 0;
    /* Mark nest on map */
    onlineMap[m_nRobotActualGridX][m_nRobotActualGridY] = NEST;
    /* Flag that nest was found */
    m_nNestFound = 1;
    /* Update nest grid */
    m_nNestGridX = m_nRobotActualGridX;
    m_nNestGridY = m_nRobotActualGridY;
  }//end looking for nest
  
  /* If looking for prey and prey graspped */
  else if ( m_nForageStatus == 0 && groundMemory[0] == 1)
  {
    /* Update forage Status */
    m_nForageStatus = 1;
    /* Asumme Path Planning is done */
    m_nPathPlanningDone = 0;
    /* Restart PathPlanning state */
    m_nState = 0;
    /* Mark prey on map */
   // onlineMap[m_nRobotActualGridX][m_nRobotActualGridY] = PREY;
    /* Flag that nest was found */
    m_nPreyFound = 1;
    /* Update nest grid */
    m_nPreyGridX = m_nRobotActualGridX;
    m_nPreyGridY = m_nRobotActualGridY;
  }
}

/******************************************************************************/
/******************************************************************************/

void CIri2Controller::PathPlanning ( unsigned int un_priority )
{
  /* Clear Map */
  for ( int y = 0 ; y < m ; y++ )
    for ( int x = 0 ; x < n ; x++ )
      map[x][y]= NO_OBSTACLE;

  if ( m_nNestFound == 1 && m_nPreyFound == 1 && m_nPathPlanningDone == 0)
  {
    m_nPathPlanningStops=0;
    m_fActivationTable[un_priority][3] = 1;
    
    /* Obtain start and end desired position */
    int xA, yA, xB, yB;
    if ( m_nForageStatus == 1)
    {
      xA=m_nRobotActualGridX;
      yA=m_nRobotActualGridY;
      xB=m_nNestGridX;
      yB=m_nNestGridY;
    }
    else
    {
      xA=m_nRobotActualGridX;
      yA=m_nRobotActualGridY;
      xB=m_nPreyGridX;
      yB=m_nPreyGridY;
    }

    /* DEBUG */
    printf("START: %d, %d - END: %d, %d\n", xA, yA, xB, yB);
    /* DEBUG */

    /* Obtain Map */
    for ( int y = 0 ; y < m ; y++ )
      for ( int x = 0 ; x < n ; x++ )
        if (onlineMap[x][y] != NO_OBSTACLE && onlineMap[x][y] != NEST && onlineMap[x][y] != PREY)
          map[x][y] = OBSTACLE;

    
    /* Obtain optimal path */
    string route=pathFind(xA, yA, xB, yB);
    /* DEBUG */
    if(route=="") cout<<"An empty route generated!"<<endl;
    cout << "Route:" << route << endl;
    printf("route Length: %d\n", route.length());
    /* DEBUG */

    /* Obtain number of changing directions */
    for (int i = 1 ; i < route.length() ; i++)
      if (route[i-1] != route[i])
        m_nPathPlanningStops++;
   
    /* Add last movement */
    m_nPathPlanningStops++;
    /* DEBUG */
    printf("STOPS: %d\n", m_nPathPlanningStops);
    /* DEBUG */

    /* Define vector of desired positions. One for each changing direction */
    m_vPositionsPlanning = new dVector2[m_nPathPlanningStops]; 

    /* Calc increment of position, correlating grid and metrics */
    double fXmov = mapLengthX/mapGridX;
    double fYmov = mapLengthY/mapGridY;

    /* Get actual position */
    dVector2 actualPos;
    //actualPos.x = robotStartGridX * fXmov;
    actualPos.x = m_nRobotActualGridX * fXmov;
    //actualPos.y = robotStartGridY * fYmov;
    actualPos.y = m_nRobotActualGridY * fYmov;

    /* Fill vector of desired positions */
    int stop = 0;
    int counter = 0;
    /* Check the route and obtain the positions*/
    for (int i = 1 ; i < route.length() ; i++)
    {
      /* For every position in route, increment countr */
      counter++;
      /* If a direction changed */
      if ((route[i-1] != route[i])) 
      {
        /* Obtain the direction char */
        char c;
        c = route.at(i-1);

        /* Calc the new stop according to actual position and increment based on the grid */
        m_vPositionsPlanning[stop].x = actualPos.x + counter * fXmov*dx[atoi(&c)];
        m_vPositionsPlanning[stop].y = actualPos.y + counter * fYmov*dy[atoi(&c)];

        /* Update position for next stop */
        actualPos.x = m_vPositionsPlanning[stop].x;
        actualPos.y = m_vPositionsPlanning[stop].y;

        /* Increment stop */
        stop++;
        /* reset counter */
        counter = 0;
      }

      /* If we are in the last update, calc last movement */
      if (i==(route.length()-1))
      {
        /* Increment counter */
        counter++;
        /* Obtain the direction char */
        char c;
        c = route.at(i);

        /* Calc the new stop according to actual position and increment based on the grid */
        m_vPositionsPlanning[stop].x = actualPos.x + counter * fXmov*dx[atoi(&c)];
        m_vPositionsPlanning[stop].y = actualPos.y + counter * fYmov*dy[atoi(&c)];

        /* Update position for next stop */
        actualPos.x = m_vPositionsPlanning[stop].x;
        actualPos.y = m_vPositionsPlanning[stop].y;

        /* Increment stop */
        stop++;
        /* reset counter */
        counter = 0;
      }

    }

    /* DEBUG */
    if(route.length()>0)
    {
      int j; char c;
      int x=xA;
      int y=yA;
      map[x][y]=START;
      for ( int i = 0 ; i < route.length() ; i++ )
      {
        c = route.at(i);
        j = atoi(&c); 
        x = x+dx[j];
        y = y+dy[j];
        map[x][y] = PATH;
      }
      map[x][y]=END;

      
      printf("\n\n");
    
    }

    /* Convert to simulator coordinates */
    for (int i = 0 ; i < m_nPathPlanningStops ; i++)
    {
      m_vPositionsPlanning[i].x -= (mapGridX * fXmov)/2;
      m_vPositionsPlanning[i].y -= (mapGridY * fYmov)/2;
      m_vPositionsPlanning[i].y = - m_vPositionsPlanning[i].y;
    }


    /* Convert to robot coordinates. FAKE!!.
     * Notice we are only working with initial orientation = 0.0 */
    for (int i = 0 ; i < m_nPathPlanningStops ; i++)
    {
      /* Traslation */ 
      m_vPositionsPlanning[i].x -= ( (robotStartGridX * fXmov) - (mapGridX * fXmov)/2 );
      m_vPositionsPlanning[i].y += ( (robotStartGridY * fYmov) - (mapGridY * fYmov)/2);
}
    /* END DEBUG */

    m_nPathPlanningDone = 1;
  }
}


/******************************************************************************/
/******************************************************************************/

void CIri2Controller::GoGoal ( unsigned int un_priority )
{

  if ( ((m_nNestFound * fBattToForageInhibitor * fBlueBattToForageInhibitor ) == 1 ) && ( (m_nPreyFound *  fBattToForageInhibitor * fBlueBattToForageInhibitor)== 1 ) )
  {
    /* Enable Inhibitor to Forage */
    fGoalToForageInhibitor = 0.0;

    /* If something not found at the end of planning, reset plans */
    if (m_nState >= m_nPathPlanningStops )
    {
      printf(" ---------------YOU LOST!!!!!!!! --------------\n");
      m_nNestFound  = 0;
      m_nPreyFound  = 0;
      m_nState      = 0;
      return;
    }

    /* DEBUG */
    printf("PlanningX: %2f, Actual: %2f\n", m_vPositionsPlanning[m_nState].x, m_vPosition.x );
    printf("PlanningY: %2f, Actual: %2f\n", m_vPositionsPlanning[m_nState].y, m_vPosition.y );
    /* DEBUG */
    
    double fX = (m_vPositionsPlanning[m_nState].x - m_vPosition.x);
    double fY = (m_vPositionsPlanning[m_nState].y - m_vPosition.y);
    double fGoalDirection = 0;

    /* If on Goal, return 1 */
    if ( ( fabs(fX) <= ERROR_POSITION ) && ( fabs(fY) <= ERROR_POSITION ) )
      m_nState++;

    fGoalDirection = atan2(fY, fX);

    /* Translate fGoalDirection into local coordinates */
    fGoalDirection -= m_fOrientation;
    /* Normalize Direction */
    while ( fGoalDirection > M_PI) fGoalDirection -= 2 * M_PI;
    while ( fGoalDirection < -M_PI) fGoalDirection+=2*M_PI;

    m_fActivationTable[un_priority][0] = fGoalDirection;
    m_fActivationTable[un_priority][1] = 1;
    m_fActivationTable[un_priority][3] = 1;
  }
}

/******************************************************************************/
/******************************************************************************/

void CIri2Controller::CalcPositionAndOrientation (double *f_encoder)
{ 
  
  /* Remake kinematic equations */
   /* Read Encoder */
  double* encoder = m_seEncoder->GetSensorReading(m_pcEpuck);
  /* Get distance between wheels */
  double fWheelsDistance = CEpuck::WHEELS_DISTANCE;

  // Calcular la distancia recorrida por cada rueda
    double di = encoder[0]; // Distancia recorrida por la rueda izquierda
    double dd = encoder[1]; // Distancia recorrida por la rueda derecha

    // Actualizar la posición y orientación del robot
    m_vPosition.x = m_vPosition.x + cos(m_fOrientation)*(dd + di)/2;
    m_vPosition.y = m_vPosition.y + sin(m_fOrientation)*(dd + di)/2;
    m_fOrientation = m_fOrientation + (dd - di)/fWheelsDistance;

}

/******************************************************************************/
/******************************************************************************/

// BFS algorithm.

string CIri2Controller::pathFind( const int & xStart, const int & yStart, 
    const int & xFinish, const int & yFinish )
{
  static int dx[4] = {-1, 1, 0, 0};
    static int dy[4] = {0, 0, -1, 1};
    static int n = MAX_MAP_SIZE; // replace with actual map dimensions
    static int m = MAX_MAP_SIZE; // replace with actual map dimensions

    static int closed_nodes_map[MAX_MAP_SIZE][MAX_MAP_SIZE] = {0};
    static int open_nodes_map[MAX_MAP_SIZE][MAX_MAP_SIZE] = {0};
    static int dir_map[MAX_MAP_SIZE][MAX_MAP_SIZE] = {0};

    queue<Node *> q;
    Node *n0;
    Node *m0 = new Node(xStart, yStart, nullptr);
    closed_nodes_map[xStart][yStart] = 1;
    open_nodes_map[xStart][yStart] = 1;
    q.push(m0);

    while (!q.empty()) {
        n0 = q.front();
        q.pop();
        int x = n0->xPos;
        int y = n0->yPos;

        if (x == xFinish && y == yFinish) {
            string path = "";
            while (n0->parent != nullptr) {
                int px = n0->parent->xPos;
                int py = n0->parent->yPos;
                if (px == x - 1) path = "U" + path;
                if (px == x + 1) path = "D" + path;
                if (py == y - 1) path = "L" + path;
                if (py == y + 1) path = "R" + path;
                x = px;
                y = py;
                n0 = n0->parent;
            }
            return path;
        }

        for (int i = 0; i < 4; ++i) {
            int xdx = x + dx[i];
            int ydy = y + dy[i];

            if (!(xdx < 0 || xdx > n - 1 || ydy < 0 || ydy > m - 1 || closed_nodes_map[xdx][ydy] == 1)) {
                m0 = new Node(xdx, ydy, n0);
                q.push(m0);
                closed_nodes_map[xdx][ydy] = 1;
                open_nodes_map[xdx][ydy] = 1;
            }
        }
    }
    return ""; // no route found
}
