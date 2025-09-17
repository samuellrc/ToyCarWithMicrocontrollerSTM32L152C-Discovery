/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdlib.h>


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define CANTIDAD 10
//SECCIONES PARA EL ADC
#define NUMERO_SECCIONES 10
//TIEMPOS CALCULADOS PARA CADA DISTANCIA
#define dist30 1765
#define dist20 1176
#define dist10 588
#define dist5 294
#define VEL_BUSQUEDA 70

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
uint8_t letra;
uint8_t num_letra = 0;
char orden[CANTIDAD];


unsigned char dist_min = 5;
unsigned char cambio_dist_min;
unsigned char dist_max = 30;
unsigned char cambio_dist_max;
uint32_t timeout = 10000;

enum msg_indice{
  adelante,
  derecha,
  izquierda,
  atras,
  stop,
  min_actualizado,
  max_actualizado,
  no_valido,
  modo_auto,
  modo_manual,
  manual_no_activado,
  manual_previamente_activo,
  auto_previamente_activo,
  aviso_distmin,
  aviso_dist10,
  aviso_dist20,
  aviso_distmax,
  girando_der,
  girando_izq,
  deshacer_giro,
  recto,
  dar_vuelta,
  camino_libre,
};
char mode_manual;
enum msg_indice ultimo_aviso = -1;
enum msg_indice mode;
char* mensajes[] = {
    "Hacia delante\n",
    "Giro a la derecha\n",
    "Giro a la izquierda\n",
    "Marcha atrás\n",
    "Parando\n",
    "Distancia mínima actualizada\n",
    "Distancia máxima actualizada\n",
    "Comando no válido\n",
    "Modo auto: ON\n",
    "Modo manual: ON\n",
    "Modo manual no activo\n",
    "Modo manual previamente activado\n",
    "Modo manual previamente activado\n",
    "Detectado obstaculo a menos de la distancia minima\n",
    "Detectado obstaculo a menos de 10cm\n",
    "Detectado obstaculo a menos de 20cm\n",
    "Detectado obstaculo a menos de la distancia maxima\n",
    "Giro a la derecha\n",
    "Giro a la izquierda\n",
    "Deshago el giro\n",
    "Continuo recto\n",
    "Vuelvo por el mismo camino\n",
    "Camino libre, sigo\n"
};



uint32_t valor_adc;
unsigned int tim_2s;
unsigned char leer_adc;

enum modos_coche {AVANZAR, ESCAPAR};
enum modos_coche modo;
char pasos_escapar;
unsigned int tiempo_giro = 1100;//TIEMPO APROXIMADO QUE TARDA EN HACER EL GIRO
unsigned int veces_giro;

enum estados{TRANSMITE, ESCANEA};
char estado, estado_anterior;
unsigned int tiempo_detras, tiempo_detras_0;
unsigned int tiempo_delante, tiempo_delante_0;
unsigned int valor_tiempo_min, valor_tiempo_max;
char recibiendo;

enum sentidos_marcha {ADELANTE, ATRAS, PARADO,ESPERA };
enum sentidos_marcha sentido = PARADO;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC_Init(void);
static void MX_TS_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
//FUNCIONES USART Y FUNCIONAMIENTO MODO AUTOMATICO
void enviar_mensaje(enum msg_indice i);
enum msg_indice ejecutar_orden(char* orden);
void resetear_modo_automatico();
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void indicar_cambio(enum msg_indice i);

//FUNCIONES DE MOVIMIENTO
void salir_escape();
void parar(void);
void retroceder(unsigned char velocidad);
void avanzar(unsigned char velocidad);
void retroceder_der(unsigned char velocidad);
void avanzar_der(unsigned char velocidad);
void retroceder_izq(unsigned char velocidad);
void avanzar_izq(unsigned char velocidad);
void girar_der(unsigned char velocidad);
void girar_izq(unsigned char velocidad);

//FUNCIONES PARA TRIGGER
void front_trigger_OFF();
void front_trigger_ON();
void back_trigger_OFF();
void back_trigger_ON();

//FUNCIONES SONIDO
void sonido_continuo();
void sonido_off();
void sonido_on();
void sonido_intermitente();

//FUNCIONES HANDLER DE INTERRUPCIONES
void TIM3_IRQHandler(void);
void TIM4_IRQHandler(void);
void EXTI0_IRQHandler(void);
void ADC1_IRQHandler(void);

//FUNCIONES ADC
void set_rangos(uint16_t valores[NUMERO_SECCIONES +1]);
uint16_t get_posicion(uint16_t valores[NUMERO_SECCIONES +1], uint16_t valor);



/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//FUNCIONES ADC
void set_rangos(uint16_t valores[NUMERO_SECCIONES +1]){

  uint16_t valor_max = 0x0fff;
  uint16_t step = valor_max / NUMERO_SECCIONES ;

  uint16_t valor = 0;
  for(uint16_t  i = 0; i<NUMERO_SECCIONES ; i++){
    valores[i] = valor;
    valor += step;
  }
  valores[NUMERO_SECCIONES ] = valor_max+1;
}

uint16_t get_posicion(uint16_t valores[NUMERO_SECCIONES +1], uint16_t valor){

  for(uint16_t i = 0; i<NUMERO_SECCIONES ; i++){
    if(valores[i]<= valor && valor <=valores[i+1])
      return i;
  }
  return -1;
}

//INTERRUPCION ADC
void ADC1_IRQHandler(void){
  if((ADC1->SR & (1 << 1))  != 0){
    valor_adc = ADC1->DR;
  }

}



//INTERRUPCION DE PA0(USER BUTTON)
void EXTI0_IRQHandler(void){
  if((EXTI -> PR & (1<<0)) != 0){
    if(sentido == PARADO) {
      sentido = ADELANTE;
    } else if (sentido == ADELANTE){
      sentido = ATRAS;
      TIM3->CCER = 0x1000;//RISING EN CH4 Y PONEMOS EL CC4E EN 1
    } else {
      sentido = PARADO;
      sonido_off();
      TIM3->CCER = 0x0010;//RISING EN CH2 Y PONEMOS EL CC2E EN 1
    }

    EXTI -> PR |= (1<<0);
  }
}


//INTERRUPCION DEL TIM4
void TIM4_IRQHandler(void){

  if((TIM4->SR & (1<<1)) != 0){
    if(estado == TRANSMITE){
      estado = ESCANEA;
      TIM4->CCR1 += 50000;
    }
    else{
      estado = TRANSMITE;
      TIM4->CCR1 += 10;   //10 us
    }
    TIM4->SR &= ~(1<<1);
  }
  if((TIM4->SR & (1<<2)) != 0){
    TIM4->CCR2 += 1000; //1 MILISEGUNDO
    tim_2s++;
    if(modo == ESCAPAR)
      veces_giro++;

    if(tim_2s == 2000){ //2 SEGUNDOS
      leer_adc = 1;
      tim_2s = 0;
    }
    if(veces_giro == tiempo_giro && modo == ESCAPAR){
      veces_giro = 0;
      pasos_escapar++;
    }

    TIM4->SR &= ~(1<<2);
  }
  if(((TIM4 -> SR) & (1<<3)) != 0){
    TIM4 -> CCR3 += 50000;
    TIM4->SR &= ~(1<<3); //LIMPIAR EL FLAG
  }
}

//FUNCIONES PARA SONIDO ENCENDIDO, APAGDO O INTERMITENTE
void sonido_intermitente(){
  TIM4->CCMR2 &= ~(1<<6);
  TIM4->CCMR2 |=  (1<<5);
  TIM4->CCMR2 |=  (1<<4);
  sonido_on();
}
void sonido_on(){
  TIM4 -> CCER |= (1<<8);

}

void sonido_off(){
  TIM4 -> CCER &= ~(1<<8);
}

void sonido_continuo(){
  TIM4->CCMR2 |=  (1<<6);
  TIM4->CCMR2 &= ~(1<<5);
  TIM4->CCMR2 &= ~(1<<4);
  sonido_on();
}

//FUNCIONES PARA LOS SENSORES(ENCENDER Y APAGAR TRIGGER
void back_trigger_ON(){
  GPIOC->BSRR |= (1<<8);
}

void back_trigger_OFF(){
  GPIOC->BSRR |= (1<<(8+16));

}

void front_trigger_ON(){
  GPIOC->BSRR |= (1<<6);

}

void front_trigger_OFF(){
  GPIOC->BSRR |= (1<<(6+16));

}


//LO CONFIGURAMOS PARA LOS ECHOS DEL SENSOR
void TIM3_IRQHandler(void){
  if( (TIM3 -> SR & (1<<4)) != 0){ //TRASERO
  if(recibiendo == 0){
    recibiendo = 1;
    TIM3->CCER = 0x3000;
    tiempo_detras_0 = TIM3->CCR4;
  }
  else{
    recibiendo = 0;
    TIM3->CCER = 0x1000;
    tiempo_detras = TIM3->CCR4 - tiempo_detras_0;
  }
  TIM3->SR &= ~(1<<4);
  }

    if( (TIM3 -> SR & (1<<2)) != 0){//DELANTERO
    if(recibiendo == 0){
      recibiendo = 1;
      TIM3->CCER = 0x0030;
      tiempo_delante_0 = TIM3->CCR2;
    }
    else{
      recibiendo = 0;

      TIM3->CCER = 0x0010;
      tiempo_delante = TIM3->CCR2 - tiempo_delante_0;
    }
    TIM3->SR &= ~(1<<2);
    }
}



//FUNCIONES DE MOVIMIENTO
void avanzar_izq(unsigned char velocidad){
  GPIOB->BSRR |=  (1<<(12+16));
  TIM2->CCR3 = velocidad;
}


void retroceder_izq(unsigned char velocidad){
  GPIOB->BSRR |=  (1<<12);
  TIM2->CCR3 = 100 - velocidad;
}

void avanzar_der(unsigned char velocidad){
  GPIOB->BSRR |=  (1<<(13+16));
  TIM2->CCR4 = velocidad;
}


void retroceder_der(unsigned char velocidad){
  GPIOB->BSRR |=  (1<<13);
  TIM2->CCR4 = 100 - velocidad;
}
void girar_der(unsigned char velocidad){
  retroceder_der(velocidad);
  avanzar_izq(velocidad);
}
void girar_izq(unsigned char velocidad){
  retroceder_izq(velocidad);
  avanzar_der(velocidad);
}

void avanzar(unsigned char velocidad){
  avanzar_izq(velocidad);
  avanzar_der(velocidad);
}


void retroceder(unsigned char velocidad){
  retroceder_izq(velocidad);
  retroceder_der(velocidad);
}

void parar(void){
  avanzar_izq(1);
  avanzar_der(1);
}

//FUNCION PARA SALIR DEL MODO ESCAPE
void salir_escape(){
  modo = AVANZAR;
  pasos_escapar = 0;
  veces_giro = 0;
  tiempo_detras = -1;
  tiempo_delante = -1;
}


//FUNCIONES HITO 4

void resetear_modo_automatico(){
  parar();
  mode_manual = 0;
  for(int i = 0; i < CANTIDAD;i++){
    orden[i] = '\0';
  }

  TIM4 -> CR1 = 0;
  TIM4 -> CNT = 0;
  TIM4 -> CCR2 = 1000;
  TIM4 -> CCR1 = 10;
  TIM4 -> CCR3 = 50000;
  TIM4 -> CR1 |= (1 << 0);
  TIM4 -> SR = 0;

  TIM3 -> CR1 = 0;
  TIM3 -> CNT = 0;
  TIM3 -> CCER = 0X0010;
  TIM3 -> CR1 |= 0X0001;
  TIM3 -> SR = 0;

  recibiendo = 0;

  tiempo_detras = -1;
  tiempo_detras_0 = 0;

  tiempo_delante = -1;
  tiempo_delante_0 = 0;

  estado_anterior = -1;
  estado = TRANSMITE;

  tim_2s = 0;
  leer_adc = 0;

  modo = AVANZAR;
  pasos_escapar = 0;
  veces_giro = 0;

}

enum msg_indice ejecutar_orden(char* orden){
  if(strcmp(orden, "MODO_MAN") == 0){
      if(mode_manual == 1){
        return manual_previamente_activo;
      } else {
        parar();
        sonido_off();
        mode_manual = 1;
        return modo_manual;
      }
  }
    if(strcmp(orden, "MODO_AUTO") == 0 ){
      if(mode_manual == 0){
        return auto_previamente_activo;
      } else{
        resetear_modo_automatico();
        return modo_auto;
      }
    }

    //AL LLEGAR AQUI EJECUTA ACCIONES DEL MODO MANUAL, SI NO ESTA EN EL MODO MANUAL LO AVISA
    if(mode_manual == 0){
        return manual_no_activado;
    }
      if(strncmp(orden, "MIN", 3) == 0){
        char num[4];
        for(int i = 0; i<4;i++)
          num[i] = '\0';
        strcpy(num, orden+3);
        cambio_dist_min = strtol(num, NULL, 10);
        if((cambio_dist_min < 5) || (cambio_dist_min > dist_max)){
          return no_valido;
        } else{
          dist_min = cambio_dist_min;
          cambio_dist_min = 0;
          valor_tiempo_min = 2*dist_min /0.034;
          return min_actualizado;
        }
      }
      if(strncmp(orden, "MAX", 3) == 0){
        char num[4];
        for(int i = 0; i<4;i++)
          num[i] = '\0';
        strcpy(num, orden+3);
        cambio_dist_max = strtol(num, NULL, 10);
        if((cambio_dist_max > 30) || (dist_min > cambio_dist_max)){
          return no_valido;
        } else {
          dist_max = cambio_dist_max;
          cambio_dist_max = 0;
          valor_tiempo_max = 2*dist_max /0.034;
          return max_actualizado;
        }
      }
      if(strcmp(orden, "GO")==0 ){
        estado = TRANSMITE;
        sentido = ADELANTE;
        avanzar(99);
        return adelante;
      }
      if(strcmp(orden, "BACK")==0 ){
        estado = TRANSMITE;
        sentido = ATRAS;
        retroceder(99);
        return atras;
      }
      if(strcmp(orden, "IZQ")==0 ){
        girar_izq(99);
        return izquierda;
      }
      if(strcmp(orden, "DER")==0 ){
        girar_der(99);
        return derecha;
      }
      if(strcmp(orden, "STOP")==0 ){
        sentido = PARADO;
        parar();
        return stop;
      }
      return no_valido;
}

void enviar_mensajes(enum msg_indice i){
  HAL_UART_Transmit(&huart1, (unsigned char*)mensajes[i],strlen(mensajes[i]), timeout);
}

void avisar_cambio(enum msg_indice i){
  if(ultimo_aviso != i){
    enviar_mensajes(i);
    ultimo_aviso = i;
  }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        if (letra == '\n') {
            // Cierre correcto de cadena
            orden[num_letra] = '\0'; //quita el ultimo caracter de la cadena

            // DEBUG: muestra lo recibido
            HAL_UART_Transmit(&huart1, (uint8_t*)"Recibido: ", 10, 100);
            HAL_UART_Transmit(&huart1, (uint8_t*)orden, strlen(orden), 100);
            HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 100);

            // Ejecutar la orden
            mode =  ejecutar_orden(orden);
            enviar_mensajes(mode);
            // Reset buffer
            for (int i = 0; i < CANTIDAD; i++)
              orden[i] = '\0';
            num_letra = 0;
        } else if (letra != '\r') {
            // Solo guarda si no es '\r' (lo descartamos)
            if (num_letra < CANTIDAD - 1) {
                orden[num_letra++] = letra;
            }
        }
        // Vuelve a habilitar la recepción
        HAL_UART_Receive_IT(&huart1, &letra, 1);
    }
}



/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC_Init();
  MX_TS_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */



  //CONFIGUTO PA0 COMO ENTRADA DIGITAL
  GPIOA -> MODER &= ~(1 << 0);
  GPIOA -> MODER &= ~(1 << (0+1));
  //CONFIGURO SU INTERRUPCION
  SYSCFG -> EXTICR[0] &= ~(1 << 0);
  SYSCFG -> EXTICR[0] &= ~(1 << 1);
  SYSCFG -> EXTICR[0] &= ~(1 << 2);
  SYSCFG -> EXTICR[0] &= ~(1 << 3);

  EXTI -> IMR |= 1;
  EXTI -> RTSR |= 1;
  NVIC -> ISER[0] |= 1 << 6;


  //CONFIGURO PB8(BUZZER) COMO FUNCION ALTERNATIVA
  GPIOB -> MODER |= (1 << (8*2 + 1));
  GPIOB -> MODER &= ~(1 << (8*2));

  GPIOB -> AFR[1] = (2 << 0);



  //CONFIGURO PC6 Y PC8(TRIGGER) COMO SALIDA DIGITAL
  GPIOC -> MODER &= ~(1 << (8*2 + 1));
  GPIOC -> MODER |=  (1 << 8*2);

  GPIOC -> MODER &= ~(1 << (6*2 + 1));
  GPIOC -> MODER |=  (1 << (6*2));



  //CONFIGURO PC9 Y PC7(ECHO) COMO AF
  GPIOC->MODER |=  (1<<(9*2+1));
  GPIOC->MODER &= ~(1<<(9*2));

  GPIOC->AFR[1] &=  ~(1<<(1*4+3));
  GPIOC->AFR[1] &=  ~(1<<(1*4+2));
  GPIOC->AFR[1] |=   (1<<(1*4+1));
  GPIOC->AFR[1] &=  ~(1<<(1*4));

  GPIOC->MODER |=  (1<<(7*2+1));
  GPIOC->MODER &= ~(1<<(7*2));

  GPIOC->AFR[0] &=  ~(1<<(7*4+3));
  GPIOC->AFR[0] &=  ~(1<<(7*4+2));
  GPIOC->AFR[0] |=   (1<<(7*4+1));
  GPIOC->AFR[0] &=  ~(1<<(7*4));


  //CONFIGURO PA2(ADC) EN ANALOGICO
  GPIOA->MODER |= (1 << (2*2+1));
  GPIOA->MODER |= (1 << (2*2));

  //CONFIGURO EL ADC
  ADC1->CR2 = 0; //APAGO EL ADC
  ADC1->CR1 = 0x00000020;

  ADC1->CR2 =0x0000412;

  ADC1->SQR1 = 0x00000000;
  ADC1->SQR5 = 0x00000002;


  ADC1->CR2 |= (1<<0); //ENCIENDO EL ADC
  while( (ADC1->SR & 0x0040)==0); //ESPERO A QUE ESTE PREPARADO
  ADC1->CR2 |= 0x40000000;
 //CONFIGURAMOS LA NVIC PARA REPETICIONES
  NVIC->ISER[0] |= (1<<18);



  //CONFIGUTO EL TIM4-CH2 PARA CONTAR LOS ms
  TIM4->CR1 = 0;
  TIM4->CR2 = 0;
  TIM4->SMCR = 0;

  TIM4->CNT = 0;

  TIM4->PSC = 31;
  TIM4->ARR = 0xFFFF;
  TIM4->CCR2 = 1000;
  TIM4->CCR1 = 10;
  TIM4 -> CCR3 = 50000;


  TIM4->DIER |= (1<<1); //ENABLE DE LA INTERRUPCION CH2
  TIM4->DIER |= (1<<2);//ENABLE DE LA INTERRUPCION CH3
  TIM4 -> DIER |= 1 << 3; // ENABLE DE LA INTERRUPCION CH4
  NVIC->ISER[0] |= (1<<30);

  TIM4->CCMR1 = 0;
  TIM4->CCER = 0;

  TIM4->CR1 |= (1<<0);
  TIM4->EGR = 0;
  TIM4->SR = 0;


  //CONFIGURO TIM3-CH2 Y TIM3-CH4 PARA EL ECHO
  TIM3->CR1 = 0;
  TIM3->CR2 = 0;
  TIM3->SMCR = 0;


  TIM3->PSC = 32-1;
  TIM3->CNT = 0;
  TIM3->ARR = 0xffff;



  TIM3->DIER |= (1<<2); // INTERRUPCION DEL CH2
  TIM3->DIER |= (1<<4); // INTERRUPCION DEL CH4

  TIM3->CCMR1 = 0x0100;
  TIM3->CCMR2 = 0x0100;

  TIM3->CCER = 0x0010;


  TIM3->CR1 |= 0x0001;
  TIM3->EGR |= 0x0001;
  TIM3->SR  = 0;

  NVIC->ISER[0] |= (1 << 29);





  //CONFIGURO PB12 Y PB13 EN SALIDA DIGITAL
  //CONFIGURO PB10 Y PB11 EN SALIDA DIGITAL
  GPIOB->MODER &= ~(1<<(12*2+1));
  GPIOB->MODER |=  (1<<(12*2));

  GPIOB->MODER |=  (1<<(10*2+1));
  GPIOB->MODER &= ~(1<<(10*2));

  GPIOB->MODER &= ~(1<<(13*2+1));
  GPIOB->MODER |=  (1<<(13*2));

  GPIOB->MODER |=  (1<<(11*2+1));
  GPIOB->MODER &= ~(1<<(11*2));

  GPIOB->AFR[1] |= 0x00001100;




  // CONFIGURACIÓN TIM2-CH3 EN PWM
  TIM2->CR2 = 0;
  TIM2->SMCR = 0;


  TIM2->CNT = 0;
  TIM2->PSC = 32-1;
  TIM2->ARR = 100-1;
  TIM2->CCR3 = 1;
  TIM2->CCR4 = 1;


  TIM2->DCR = 0;
  TIM2->DIER = 0x0000;

  TIM2->CCMR2 = 0;

  //CH3
  TIM2->CCMR2 |= (1<<3);

  TIM2->CCMR2 |= (1<<6);
  TIM2->CCMR2 |= (1<<5);
  TIM2->CCMR2 &= ~(1<<4);

  //CH4
  TIM2->CCMR2 |= (1<<11);

  TIM2->CCMR2 |= (1<<14);
  TIM2->CCMR2 |= (1<<13);
  TIM2->CCMR2 &= ~(1<<12);

  TIM2->CCER |= (1<<8);
  TIM2->CCER |= (1<<12);

  TIM2->CR1 |= (1<<7);
  TIM2->EGR |= (1<<0);
  TIM2->CR1 |= (1<<0);
  TIM2->SR = 0;


  //INICIALIZO LAS VARIABLES DE ESTADO
  recibiendo = 0;

  tiempo_detras = -1;
  tiempo_detras_0 = 0;

  tiempo_delante = -1;
  tiempo_delante_0 = 0;

  estado_anterior = -1;
  estado = TRANSMITE;




  uint16_t posicion = 0;
  uint16_t valores[NUMERO_SECCIONES+1];
  set_rangos(valores);

  tim_2s = 0;
  leer_adc = 0;
  sonido_off();

  char velocidad_max = 1;
  char velocidad = velocidad_max;

  modo = AVANZAR;
  pasos_escapar = 0;
  veces_giro = 0;


  char leer_postgiro = 0;

  valor_tiempo_min = dist5;
  valor_tiempo_max = dist30;

  mode_manual = 1;
  uint8_t* msg = (uint8_t*)"ready!\n";
  for(int i = 0; i<CANTIDAD; i++){
      orden[i] = '\0';
  }
  HAL_UART_Transmit(&huart1, msg, strlen((char*)msg) , timeout);
  HAL_UART_Receive_IT(&huart1, &letra, 1);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    if(mode_manual == 0){
      //LA LECTURA DEL ADC SE HACE CADA 2 SEGUNDOS(CONTROLADO POR EL TIM4-CH2
      if(leer_adc == 1){
        leer_adc = 0;
        posicion = get_posicion(valores, valor_adc);
        velocidad_max = 50 + posicion*6;
        if(velocidad_max>99)
          velocidad_max = 99;
      }


      //MAQUINA DE ESTADO QUE CONTROLA EL FUNCIONAMIENTO DE LOS SENSORES
      if(estado_anterior != estado){
        estado_anterior = estado;
        switch(estado){
        case TRANSMITE:
          if(sentido == ADELANTE){
            front_trigger_ON();
          }
          else if(sentido == ATRAS){
            back_trigger_ON();
          }
          break;
        case ESCANEA:
            if(sentido == ADELANTE){
              front_trigger_OFF();
          }
            else if(sentido == ATRAS){
              back_trigger_OFF();
            }
            break;
        }
    }









    //MAQUINA DE ESTADOS PARA "ESCAPAR"(EVITAR OBSTACULOS)
      if(modo == ESCAPAR){
        switch(pasos_escapar){
        case 0: //GIRO DERECHA
          if(sentido == ADELANTE){
            retroceder_der(velocidad);
            avanzar_izq(1);
            avisar_cambio(girando_der);
          }
          else if(sentido == ATRAS){
            avanzar_der(velocidad);
            retroceder_izq(1);
            avisar_cambio(girando_der);
          }
          leer_postgiro = 1;
          break;
        case 1: //COMPRUEBO DISTANCIA Y ELIJO SI VUELVO A POSICION DE ORIGEN O AVANZO
          if(sentido == ADELANTE){
            if(tiempo_delante > dist20 && leer_postgiro == 1){
              salir_escape();
              avisar_cambio(recto);
            }
            avanzar_der(velocidad);
            avanzar_izq(1);
            avisar_cambio(deshacer_giro);
          }
          else if(sentido == ATRAS){
            if(tiempo_detras> dist20 && leer_postgiro == 1){
              salir_escape();
              avisar_cambio(recto);
            }
            retroceder_der(velocidad);
            avanzar_izq(1);
            avisar_cambio(deshacer_giro);
          }
          leer_postgiro = 0;

          break;
        case 2: //GIRO IZQUIERDA
          if(sentido == ADELANTE){
            retroceder_izq(velocidad);
            avanzar_der(1);
            avisar_cambio(girando_izq);
          }
          else if(sentido == ATRAS){
            avanzar_izq(velocidad);
            avanzar_der(1);
            avisar_cambio(girando_izq);
          }
          leer_postgiro = 1;
          break;
        case 3: //COMPRUEBO DISTANCIA Y ELIJO SI VUELVO A GIRAR A LA IZQ PARA CAMBIAR DE SENTIDO O AVANZO
          if(sentido == ADELANTE){
            if(tiempo_delante > dist20 && leer_postgiro == 1){
              salir_escape();
              avisar_cambio(recto);
            }
            retroceder_izq(velocidad);
            avanzar_der(1);
            avisar_cambio(dar_vuelta);
          }
          else if(sentido == ATRAS){
            if(tiempo_detras > dist20 && leer_postgiro == 1){
              salir_escape();
              avisar_cambio(recto);
            }
            avanzar_izq(velocidad);
            avanzar_der(1);
            avisar_cambio(dar_vuelta);
          }
          leer_postgiro = 0;
          break;
        case 4: //SALGO DEL ESCAPE
          salir_escape();
          avisar_cambio(recto);
          break;
        }
        if(modo == ESCAPAR)
          continue;
      }

    //ESTABLEZCO VELOCIDAD Y SONIDO EN FUNCION DE LA DISTANCIA AL OBSTACULO
      if(tiempo_detras < valor_tiempo_min || tiempo_delante< valor_tiempo_min){ // < DISTANCIA MINIMA(INICIALMENTE 5cm)
        velocidad = 1; //DETENGO EL COCHE
        sonido_continuo();
        avisar_cambio(aviso_distmin);
      }
      else{



        if(tiempo_detras < dist10 || tiempo_delante< dist10){ // 10 cm
          sonido_intermitente();
          velocidad = 50 + (velocidad_max-50)/8;
          avisar_cambio(aviso_dist10);
          if(modo == AVANZAR){
            velocidad = VEL_BUSQUEDA;
            modo = ESCAPAR;
          }

        }
        else{
          if(tiempo_detras < dist20 || tiempo_delante< dist20){ //< 20 cm
            sonido_intermitente();
            velocidad = 50 + (velocidad_max-50)/4;
            avisar_cambio(aviso_dist20);
          }
          else{
            if(tiempo_detras < valor_tiempo_max || tiempo_delante< valor_tiempo_max){ //< DISTANCIA MAX(INICIALMENTE 30cm)
              sonido_intermitente();
              velocidad = 50 + (velocidad_max-50)/2;
              avisar_cambio(aviso_distmax);
            }
            else{//NO SE DETECTA NADA
              velocidad = velocidad_max;
              sonido_off();

            }
          }
        }
      }

      if(sentido == ADELANTE){
        avanzar(velocidad);
      } else if(sentido == ATRAS) {
        retroceder(velocidad);
      } else {
        parar();
      }
    } else {
      if(leer_adc == 1){
        leer_adc = 0;
        posicion = get_posicion(valores, valor_adc);
        velocidad_max = 50 + posicion*6;
        if(velocidad_max>99)
          velocidad_max = 99;
      }


      //MAQUINA DE ESTADO QUE CONTROLA EL FUNCIONAMIENTO DE LOS SENSORES
      if(estado_anterior != estado){
        estado_anterior = estado;
        switch(estado){
        case TRANSMITE:
          if(sentido == ADELANTE){
            front_trigger_ON();
          }
          else if(sentido == ATRAS){
            back_trigger_ON();
          }
          break;
        case ESCANEA:
            if(sentido == ADELANTE){
              front_trigger_OFF();
          }
            else if(sentido == ATRAS){
              back_trigger_OFF();
            }
            break;
        }
    }









    //MAQUINA DE ESTADOS PARA "ESCAPAR"(EVITAR OBSTACULOS)
      if(modo == ESCAPAR){
        switch(pasos_escapar){
        case 0: //GIRO DERECHA
          if(sentido == ADELANTE){
            retroceder_der(velocidad);
            avanzar_izq(1);
            avisar_cambio(girando_der);
          }
          else if(sentido == ATRAS){
            avanzar_der(velocidad);
            retroceder_izq(1);
            avisar_cambio(girando_der);
          }
          leer_postgiro = 1;
          break;
        case 1: //COMPRUEBO DISTANCIA Y ELIJO SI VUELVO A POSICION DE ORIGEN O AVANZO
          if(sentido == ADELANTE){
            if(tiempo_delante > dist20 && leer_postgiro == 1){
              salir_escape();
              avisar_cambio(recto);
            }
            avanzar_der(velocidad);
            avanzar_izq(1);
            avisar_cambio(deshacer_giro);
          }
          else if(sentido == ATRAS){
            if(tiempo_detras> dist20 && leer_postgiro == 1){
              salir_escape();
              avisar_cambio(recto);
            }
            retroceder_der(velocidad);
            avanzar_izq(1);
            avisar_cambio(deshacer_giro);
          }
          leer_postgiro = 0;

          break;
        case 2: //GIRO IZQUIERDA
          if(sentido == ADELANTE){
            retroceder_izq(velocidad);
            avanzar_der(1);
            avisar_cambio(girando_izq);
          }
          else if(sentido == ATRAS){
            avanzar_izq(velocidad);
            avanzar_der(1);
            avisar_cambio(girando_izq);
          }
          leer_postgiro = 1;
          break;
        case 3: //COMPRUEBO DISTANCIA Y ELIJO SI VUELVO A GIRAR A LA IZQ PARA CAMBIAR DE SENTIDO O AVANZO
          if(sentido == ADELANTE){
            if(tiempo_delante > dist20 && leer_postgiro == 1){
              salir_escape();
              avisar_cambio(recto);
            }
            retroceder_izq(velocidad);
            avanzar_der(1);
            avisar_cambio(dar_vuelta);
          }
          else if(sentido == ATRAS){
            if(tiempo_detras > dist20 && leer_postgiro == 1){
              salir_escape();
              avisar_cambio(recto);
            }
            avanzar_izq(velocidad);
            avanzar_der(1);
            avisar_cambio(dar_vuelta);
          }
          leer_postgiro = 0;
          break;
        case 4: //SALGO DEL ESCAPE
          salir_escape();
          avisar_cambio(recto);
          break;
        }
        if(modo == ESCAPAR)
          continue;
      }

    //ESTABLEZCO VELOCIDAD Y SONIDO EN FUNCION DE LA DISTANCIA AL OBSTACULO
      if(tiempo_detras < valor_tiempo_min || tiempo_delante< valor_tiempo_min){ // < DISTANCIA MINIMA(INICIALMENTE 5cm)
        velocidad = 1; //DETENGO EL COCHE
        sonido_continuo();
        avisar_cambio(aviso_distmin);
      }
      else{


        if(tiempo_detras < dist10 || tiempo_delante< dist10){ // 10 cm
          sonido_intermitente();
          velocidad = 50 + (velocidad_max-50)/8;
          avisar_cambio(aviso_dist10);
          if(modo == AVANZAR){
            velocidad = VEL_BUSQUEDA;
            modo = ESCAPAR;
          }

        }
        else{
          if(tiempo_detras < dist20 || tiempo_delante< dist20){ //< 20 cm
            sonido_intermitente();
            velocidad = 50 + (velocidad_max-50)/4;
            avisar_cambio(aviso_dist20);
          }
          else{
            if(tiempo_detras < valor_tiempo_max || tiempo_delante< valor_tiempo_max){ //< DISTANCIA MAX(INICIALMENTE 30cm)
              sonido_intermitente();
              velocidad = 50 + (velocidad_max-50)/2;
              avisar_cambio(aviso_distmax);
            }
            else{//NO SE DETECTA NADA
              velocidad = velocidad_max;
              sonido_off();

            }
          }
        }
      }

    if(sentido == ADELANTE){
        avanzar(velocidad);
      } else if(sentido == ATRAS) {
        retroceder(velocidad);
      } else {
        parar();
      }
    }


    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  RCC_OscInitStruct.PLL.PLLDIV = RCC_PLL_DIV3;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC_Init(void)
{

  /* USER CODE BEGIN ADC_Init 0 */

  /* USER CODE END ADC_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC_Init 1 */

  /* USER CODE END ADC_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc.Instance = ADC1;
  hadc.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc.Init.Resolution = ADC_RESOLUTION_12B;
  hadc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc.Init.LowPowerAutoWait = ADC_AUTOWAIT_DISABLE;
  hadc.Init.LowPowerAutoPowerOff = ADC_AUTOPOWEROFF_DISABLE;
  hadc.Init.ChannelsBank = ADC_CHANNELS_BANK_A;
  hadc.Init.ContinuousConvMode = DISABLE;
  hadc.Init.NbrOfConversion = 1;
  hadc.Init.DiscontinuousConvMode = DISABLE;
  hadc.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_CC3;
  hadc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc.Init.DMAContinuousRequests = DISABLE;
  if (HAL_ADC_Init(&hadc) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_4CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC_Init 2 */

  /* USER CODE END ADC_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TS Initialization Function
  * @param None
  * @retval None
  */
static void MX_TS_Init(void)
{

  /* USER CODE BEGIN TS_Init 0 */

  /* USER CODE END TS_Init 0 */

  /* USER CODE BEGIN TS_Init 1 */

  /* USER CODE END TS_Init 1 */
  /* USER CODE BEGIN TS_Init 2 */

  /* USER CODE END TS_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pins : SEG14_Pin SEG15_Pin SEG16_Pin SEG17_Pin
                           SEG18_Pin SEG19_Pin SEG20_Pin SEG21_Pin
                           SEG22_Pin SEG23_Pin */
  GPIO_InitStruct.Pin = SEG14_Pin|SEG15_Pin|SEG16_Pin|SEG17_Pin
                          |SEG18_Pin|SEG19_Pin|SEG20_Pin|SEG21_Pin
                          |SEG22_Pin|SEG23_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF11_LCD;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SEG0_Pin SEG1_Pin SEG2_Pin COM0_Pin
                           COM1_Pin COM2_Pin SEG12_Pin */
  GPIO_InitStruct.Pin = SEG0_Pin|SEG1_Pin|SEG2_Pin|COM0_Pin
                          |COM1_Pin|COM2_Pin|SEG12_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF11_LCD;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : SEG6_Pin SEG7_Pin SEG8_Pin SEG9_Pin
                           SEG10_Pin SEG11_Pin SEG3_Pin SEG4_Pin
                           SEG5_Pin SEG13_Pin COM3_Pin */
  GPIO_InitStruct.Pin = SEG6_Pin|SEG7_Pin|SEG8_Pin|SEG9_Pin
                          |SEG10_Pin|SEG11_Pin|SEG3_Pin|SEG4_Pin
                          |SEG5_Pin|SEG13_Pin|COM3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF11_LCD;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
