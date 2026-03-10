/*
 * LineTrackerRobot.c
 *
 * Created: 29/10/2025 14:02:56
 * Author : User
 */ 
#include <avr/io.h>
#include <stdio.h>
#include <avr/interrupt.h>

#define F_CPU 16000000UL
#define BAUD 9600


#define BASE_SPEED_CURVE 150
#define BASE_SPEED_STRAIGHT 200
#define MAX_ADJUST_PID_CURVE 100
#define MAX_ADJUST_PID_STRAIGHT 50
//Motores Variaveis

#define in1 PB0    //D8     // Motor Direito +
#define in2 PD7    //D7     // Motor Direito -
#define in3 PB2    //D10    //Motor Esquerdo+
#define in4 PB4    //D12     // Motor Esquerdo-

// PWM Outputs (velocidade)
#define enA PD6 // D6 -  OC0A (Motor Direito)
#define enB PD5 // D5 -  OC0B (Motor Esquerdo)

/////////////PID e Timer/////////////////////
volatile uint8_t pid_flag = 0;
volatile uint8_t calib_flag = 1;
volatile uint8_t calib_counter = 0;

//////////////Structs da Linha/////////////////////////

typedef struct{
	float pos;
	float denom;
}LineInfo;

typedef enum{
	STATE_STRAIGHT,
	STATE_CURVE,
	STATE_LINE_LOST,
	STATE_INTERSECTION,
	STATE_L_TURN
}LineCase;

//----------------------------------Timers------------------------------

//Funçao LED 1Hz
void config_Timer_LED(){
	DDRB |= (1 << PB1);
	
	TCCR1B |= (1 << WGM12);
	
	TCCR1A |= (1 << COM1A0);
	TCCR1B |= (1 << CS12) | (1 << CS10);
	
	OCR1A = 7811;
	
	TIMSK1 = (1 << OCIE1A);//Ativa a comparaçao
}

//Funçao CTC de 2ms
void config_Timer_PID(){
	TCCR2A = (1 << WGM21);//Modo CTC
	TCCR2B = (1 << CS22) | (1 << CS20); // prescaler 128
	OCR2A = 249; //conta para dar 2ms
	
	TIMSK2 = (1 << OCIE2A); //enabla time compare A
}


//Ativa flag do PID
ISR(TIMER2_COMPA_vect){
	pid_flag = 1;
}


//Ativa flag da Calibracao
ISR(TIMER1_COMPA_vect){
	calib_counter++;
	if(calib_counter >= 20){
		calib_flag = 0;
		calib_counter = 0;
		TIMSK1 &= ~(1 << OCIE1A);
	}
}

//----------------------------funcoes de auxilio------------------------------------

float MaxValue_Float(float a, float b){
	return (a > b) ? a : b;
}


float MinValue_Float(float a, float b){
	return (a < b) ? a : b;
}

uint16_t MaxValue(uint16_t a, uint16_t b){
	return (a > b) ? a : b; 
}


uint16_t MinValue(uint16_t a, uint16_t b){
	return (a < b) ? a : b;
}

//---------------------------------UART -----------------------------------------
/*
void UART_Init() {
	unsigned int ubrr = (F_CPU / 16 / BAUD -1);
	UBRR0H = (unsigned char)(ubrr >> 8);
	UBRR0L = (unsigned char)ubrr;
	UCSR0B = (1 << TXEN0);
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8 bits
}

void UART_Transmit(char data) {
	while (!(UCSR0A & (1 << UDRE0)));
	UDR0 = data;
}

void UART_SendString(const char *str) {
	while (*str) {
		UART_Transmit(*str++);
	}
}
*/
//-------------------------------------ADC------------------------------------------------

void ADC_Init(void) {
	ADMUX = (1 << REFS0);               // AVcc como referência
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1); // prescaler 64
}


uint16_t ADC_Read(uint8_t channel) {
	ADMUX = (ADMUX & 0xF0) | (channel & 0x0F);
	ADCSRA |= (1 << ADSC);
	while (ADCSRA & (1 << ADSC));
	return ADC;
}

//-----------------------------------------Sensores-----------------------------------------

//Inicializa os vetores max e min
void Init_Sensor_Max_Min(uint16_t *valor_max, uint16_t *valor_min, int tamanho){
	for(int i =0; i < tamanho ; i++){
		valor_max[i] = 0;
		valor_min[i] = 1023;
	}
}


//Lê os 5 sensores e envia o resultado para o array *sensor
void Read_Sensor(uint16_t *sensor, int tamanho){
	for(int i=0 ; i < tamanho ;i++)
	{
		sensor[i] = ADC_Read(i);
	}
}

//----------------------------------------Linha-------------------------------------------------------------

//recebe os valores lidos pelos sensores e faz um array com os valores maiores e menores lidos em cada um dos sensores
void MaxValue_Black_White(uint16_t *sensor,int tamanho ,uint16_t *valor_max, uint16_t *valor_min){
	for(int i=0; i< tamanho; i++){
		valor_max[i] = MaxValue(valor_max[i], sensor[i]);
		valor_min[i] = MinValue(valor_min[i], sensor[i]);
	}
}

LineCase Line_State(float denom, float pos, uint16_t *sensor){
	//linha perdida
	if(denom == 0){
		return STATE_LINE_LOST;
	}
	//cruzamentos
	if(denom >= 4000){
		return STATE_INTERSECTION;
	}
	//robo centralizado
	if((pos > -300) && (pos < 300)){
		return STATE_STRAIGHT;
	}
	//curva de 90 graus
	if((sensor[0] > 800 && sensor[1] > 800 && sensor[2] < 150 && sensor[3] < 150 && sensor[4] < 150)||
	(sensor[0] < 150 && sensor[1] < 150 && sensor[2] < 150 && sensor[3] > 800 && sensor[4] > 800)){
		return STATE_L_TURN;
	}
	return STATE_CURVE;
}

//retorno de um numero float de -2000 a 2000 correspondente à posiçao da linha
//Como melhorar esta funçao ( Theresholds, que elimina ruido. Por exemplo <100)

LineInfo Line_Position(uint16_t *sensores, uint16_t *valor_max, uint16_t *valor_min, int tamanho){
	float num = 0.0f;
	float denom = 0.0f;
	float normValue;
	LineInfo info;
	
	for(int i=0; i< tamanho; i++){
		int range = valor_max[i] - valor_min[i];
		if (range < 1){
			range = 1;
		}
		
		//Normalizar de 0 a 1000 cada sensor
		float normalized = (float)(sensores[i] - valor_min[i]) * 1000.0f/ (float)range;
		
		if(normalized < 0.0f) normalized = 0;
		if(normalized > 1000.0f)normalized = 1000.0f;
		
		
		//Inverte o numero do sensor e ignorar 'ruidos'
		normValue = 1000.0f - normalized;
		
		
		//Condicoes de threshold (ainda falta algumas)
		if(normValue <= 100.0f)normValue = 0.0f;
		
	
		//Media ponderada valor de -2000 até 2000
		float pos = (float)(i * 1000.0f) - ((float)(tamanho - 1) * 1000.0f / 2.0f);
		
		num += pos * normValue;
		denom += normValue;
	}
	
	//Caso nenhum sensor esteja em cima da linha
	if(denom == 0.0f){
		info.denom = 0.0f;
		info.pos = 0.0f;
	}
	else{
		info.denom = denom;
		info.pos = num/denom;
	}
	return info;
}

//Ultima posiçao que realmente interessa antes do robo ficar no 'Line Lost State'

float Last_Relevant_Position(LineInfo line ){
	static float last_position = 0.0f;
	
	if (line.denom >= 500 && (line.pos < -500 || line.pos > 700)){
		last_position = line.pos;
	}
	return last_position;
}

//------------------------------PID---------------------------------------

float Control_PID(float Error){
	float P, I, D, output_pid;
	static float Previous_Error = 0;
	static float Acum_Error = 0;
	
	const float T = 0.002;
	const float Kp = 0.075;
	const float Kd = 0.02;
	const float Ki = 0;
	
	Acum_Error += Error;
	
	P = Kp * Error; 
	D = Kd * (Error - Previous_Error) / T;
	I = Ki * Acum_Error * T;
	
	output_pid = P + D + I;
	
	Previous_Error = Error;
	
	return output_pid; //correção em relação à linha
}

/* ----------------------- Motores (L298N) -----------------------------------

   IN1/IN2 -> PB0/PB4 (right motor)
   IN3/IN4 -> PB2/PB3 (left  motor)
   ENA -> OC0A (PD6), ENB -> OC0B (PD5)
*/

void Init_PWM_Motor(){	
	 DDRD |= (1 << enA) | (1 << enB);    // Configure enA (PD6) & enB (PD5) as output
	 
	 TCCR0A |= (1 << WGM00) | (1 << WGM01);       // Fast PWM
	 TCCR0A |= (1 << COM0A1) | (1 << COM0B1);     // Non-inverting (Clear OC0B on compare match, set OC0B at BOTTOM)
	 
	 TCCR0B |= (1 << CS01) | (1 << CS00);     // Prescaler = 64 ? PWM a ~1kHz, timer 0, 8 bits
	 
	 OCR0A = 0;      // PWM Motor Direito  (enA)	 
	 OCR0B = 0;        // PWM Motor Esquerdo (enB)
 }

 
void Init_Motores(void){
	    DDRB |= (1 << in1)  | (1 << in3) | (1 << in4);
		DDRD |= (1 << in2);
		
	     //Se quiser garantir motores parados no arranque:
		PORTB &= ~((1 << in1)| (1 << in3) | (1 << in4)); 
		PORTD &= ~ (1 << in2);
}
    
void Right_Motor( int speed){     //Motor A

	// Limitar PWM
	if (speed > 255) speed = 255;       // Velocidade máxima para frente
	if (speed < -255) speed = -255;      // Velocidade máxima para trás

	if (speed >= 0) {
		// Forward
		PORTB |=  (1 << PB0);   // in1 HIGH  (activated)
		PORTD &= ~(1 << PD7);   // in2 LOW (deactivated)
		OCR0A= speed;
		
	} else {
		// Backward
		PORTB &= ~(1 << PB0);  // in1 (deactivated)
		PORTD |=  (1 << PD7);   // in2 (activated)
		OCR0A = -speed;
	}
}
		

void Left_Motor(int speed){     // Motor B
	
	 // Limitar PWM
	 if (speed > 255) speed = 255;
	 if (speed < -255) speed = -255;

	 if (speed >= 0) {
		 // Forward
		 PORTB |=  (1 << PB2);   // in3 HIGH  (activated)
		 PORTB &= ~(1 << PB4);   // in4 LOW   (deactivated)
		 OCR0B = speed;
	 }
	 else {
		 // Backward
		 PORTB &= ~(1 << PB2);   //(deactivated)
		 PORTB |=  (1 << PB4);    // (activated)
		 OCR0B = -speed;
	 }
 }

// Função principal para conduzir os dois motores
void Motores(int right_speed, int left_speed){
	Right_Motor(right_speed);
	Left_Motor(left_speed);
}

//---------------------------------------Main-------------------------------------------

int main(){
	//UART_Init();	
	ADC_Init();
	config_Timer_LED();
	config_Timer_PID();
	Init_Motores();
	Init_PWM_Motor();
	
	sei();
	
	LineInfo line;
	LineCase state;
	float pid_output = 0;
	
	int max_adjust_pid = 0;
	int base_speed = 0;
	float last_pos = 0;
	
	const uint8_t N_sensores = 5;
	uint16_t sensores [5];
	uint16_t valor_max[5];
	uint16_t valor_min[5];
//-------------------------------------Calibracao---------------------------------------
	
	Init_Sensor_Max_Min(valor_max,valor_min, N_sensores);
	while(1){
		//Calibracao
		if(calib_flag){
			Read_Sensor(sensores, N_sensores);
			MaxValue_Black_White(sensores, N_sensores, valor_max, valor_min);
		}
//--------------------------------------Parte Principal----------------------------------
	
		if(pid_flag && calib_flag == 0){
			pid_flag = 0;
			Read_Sensor(sensores, N_sensores); // Ler sensores
			line = Line_Position(sensores,valor_max,valor_min, N_sensores);
			last_pos = Last_Relevant_Position(line);//ultima posiçao antes de perder a linha
			state = Line_State(line.denom,line.pos, sensores);
			
			switch (state){
				case STATE_STRAIGHT:
					base_speed = BASE_SPEED_STRAIGHT;
					max_adjust_pid = MAX_ADJUST_PID_STRAIGHT;
					pid_output = Control_PID(line.pos);
					break;
					
				case STATE_CURVE:
					base_speed = BASE_SPEED_CURVE;
					max_adjust_pid = MAX_ADJUST_PID_CURVE;
					pid_output = Control_PID(line.pos);
					break;
										
				case STATE_LINE_LOST:
					if (last_pos > 0)
					{
						Motores(-150,150);
					} 
					else
					{
						Motores(150,-150);
					}
					break;
				case STATE_INTERSECTION:
					Motores(180,180);
					break;
					
			}
			
			if(state == STATE_CURVE || state == STATE_STRAIGHT){
			
				if (pid_output > max_adjust_pid) pid_output = max_adjust_pid;
				if (pid_output < -max_adjust_pid) pid_output = -max_adjust_pid;		
				Motores(base_speed - pid_output, base_speed + pid_output);
			}
		}
	}
	return 0;
}




