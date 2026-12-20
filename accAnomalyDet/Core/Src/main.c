/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  *
  * UFPA     Universidade Federal do Para
  * FCT      Faculdade de Engenharia da Computacao e Telecomunicaçoes
  * LASSE    Nucleo de P&D em Telecomunicacoes, Automacaoo e Eletronica
  * Autores: Adalbery Castro e Flavio Leite
  * Data:    27 de outubro de 2026
  *
  ******************************************************************************
  *
  * Detect Anomalies
  * Detecta anomalias em sinal com aprendizado no proprio dispositivo.
  * Identifica padroes incomuns em dados por meio de modelos capazes de se
  * adaptar e acumular conhecimento de forma incremental durante uma fase de
  * aprendizado, a fim de prever possiveis comportamentos anomalos.
  *
  ******************************************************************************
  *
  * Codigo para microcontrolador STM32 (G474RE) realizar leitura do acelerometro
  * BMI160 para treinamento e inferencias de modelo de inteligencia artificial
  * no microcontrolador utilizando biblioteca gerada pelo programa
  * NanoEdgeAI Studio (NEAI), Ferramenta automatizada de aprendizado de maquina (ML)
  * para desenvolvedores STM32.
  * https://wiki.st.com/stm32mcu/wiki/AI:NanoEdge_AI_Library_for_anomaly_detection_(AD)
  * https://www.st.com/en/development-tools/nanoedgeaistudio.html
  * https://stm32ai.st.com/nanoedge-ai/
  *
  ******************************************************************************
  *
  * Operacao
  * 1) Captura amostras de aceleracao do BMI160
  * 2) Realiza sequencia de treino, se necessario
  * 3) Realiza inferencia sobre os dados coletados
  * 4) Retorna para 3)
  *
  ******************************************************************************
  *
  * Inclusao no STM32CubeIDE dos Arquivos gerados pelo NanoEdge
  *   1) Copie os aquivos NanoEdgeAI.h libneai.a (gerados pelo NanoEdge)
  *      para pasta(s) do projeto no STM32CubeIDE
  *   2) Informar ao compilador onde encontrar os arquivos do NanoEdge
  *   3) Clique com o botao direito no seu projeto e depois clique em Properties
  *   4) Navegue para C/C++ General / Paths and Symbols
  *   5) Na aba Includes clique em add... e inclua o caminho do arquivo NanoEdgeAI.h
  *      (ex: /${ProjName}/nanoEdge/Inc)
  *   6) Na aba Library Paths clique em add... e adicione o caminho para a pasta
  *      onde se encontra o arquivo libneneai.a (ex: /${ProjName}/nanoEdge/Lib)
  *   7) Navegue para C/C++ Build / Settings
  *   8) Em MCU GCC Linker / Libraries:
  *      No campo Libraries (-l), adicione: neai (o nome do arquivo sem o prefixo lib e a extensão .a)
  *      No campo Library search path (-L), deve have o caminho do arquivo libneneai.a
  *      (ex: ${workspace_loc:/${ProjName}/nanoEdge/Lib})
  *
  ******************************************************************************
  *
  * neai_state: the possible statuses:
  * NEAI_OK: library working as expected
  * NEAI_ERROR: internal error with the library
  * NEAI_NOT_INITIALIZED: learn or detect functions were called without running the init function first; initialize your library
  * NEAI_INVALID_PARAM: neai function was called with one or more incorrect or missing parameters
  * NEAI_NOT_SUPPORTED: board not supported
  * NEAI_LEARNING_DONE: returned by learn() once the minimum number of learning iterations is reached
  * NEAI_LEARNING_IN_PROGRESS: fail-safe to prevent insufficient number of learning iterations; returned by learn() until the minimum is reached, and by detect() if called too early; run more iterations
  *
  ******************************************************************************
*/
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "NanoEdgeAI.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// definicoes de endereco, registradores e comandos para uso do acelerometro BMI160
// endereco I2C depende do nivel aplicado ao pino SDO:
//   SDO = GND  -> endereco 7 bits = 0x68  -> endereco 8 bits (write) = 0xD0
//   SDO = VDD  -> endereco 7 bits = 0x69  -> endereco 8 bits (write) = 0xD2
// modulo utilizado: SDO conectado em VDD, portanto endereco = 0x69 (0x69<<1 = 0xD2)
#define BMI160_DATA_START       0x12 //endereco 0x12 a 0x17 para o BMI160
#define BMI160_ADDR             0xD2 //endereco do BMI160. 0x69<<1 = 0xD2
#define BMI160_CHIP_ID          0x00 //endereco do CHIP ID. Receber 0xD1 do BMI160
#define BMI160_CMD              0x7E //endereco do registrador de comando. Comandos para o BMI160
#define BMI160_ACC_CONF         0x40 //endereco de configuracao do acelerometro: taxa de amostragem, filtros e desempenho
#define BMI160_ACC_RANGE        0x41 //endereco de configuracao da escala de aceleracao g-range
#define BMI160_INT_EN_1         0x51 //endereco para ativacao de interrupcoes do acelerometro
#define BMI160_INT_MAP_1        0x56 //endereco para rotear interrupcoes para o pino INT1
#define BMI160_INT_OUT_CTRL     0x53 //endereco para configuracao do comportamento dos pinos INT1 e INT2
#define BMI160_CMD_ACC_NORMAL   0x11 //define acelerometro em modo normal. Escrever no endereco 0x7E
#define BMI160_CMD_GYR_SUSPEND  0x14 //define giroscopio em modo suspenso. Escrever no endereco 0x7E
#define BMI160_CMD_SOFTRESET    0xB6 //reset interno do BMI160. Escrever no endereco 0x7E
#define accFator2g          16384.0f //acelerometro, fator conversao de dados cru (±2 g) para real
#define SIGNAL_LENGTH           1024 //numero de amostras por buffer
#define AXIS_NUMBER                3 //numero de eixos
#define LEARNING_ITERATIONS       20 //numero de interacoes de treino. Indicado pelo NanoEdge
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

/* USER CODE BEGIN PV */
uint8_t rxData[6];      //Armazena aceleracao. Endereco 0x12 a 0x17 no BMI160
uint8_t newBuffer  = 1; //0 = input_signal recebe amostras. 1 = input_signal completo e nao recebe amostras
float   input_signal[SIGNAL_LENGTH * AXIS_NUMBER]; // Buffer para sinal de entrada
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
//Escreve um byte no I2C.
static void sensorWrite(uint8_t reg, uint8_t data)
{
  HAL_I2C_Mem_Write(&hi2c1, BMI160_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, HAL_MAX_DELAY);
}

//Ler varios bytes do I2C. Funcao bloqueante
static void sensorRead(uint8_t reg, uint8_t *buf, uint8_t len)
{
  HAL_I2C_Mem_Read(&hi2c1, BMI160_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, HAL_MAX_DELAY);
}

/* Inicialização do BMI160 */
void bmi160Init(void)
{ uint8_t chip_id = 0;
  sensorWrite(BMI160_CMD, BMI160_CMD_SOFTRESET); //Reset
  HAL_Delay(100); //Atraso

  sensorRead(BMI160_CHIP_ID, &chip_id, 1); //Verifica Chip ID. Deve receber 0xD1 do BMI160
  while(chip_id != 0xD1)
  { printf("chip_id error. Can not recognize BMI160\r\n");
    printf("BMI160 chip_id: 0x%02X. Should be 0xD1\r\n", chip_id);
    HAL_Delay(2000); //Atraso
    sensorRead(BMI160_CHIP_ID, &chip_id, 1); //Verifica Chip ID
  }

  sensorWrite(BMI160_CMD, BMI160_CMD_GYR_SUSPEND); //Giroscopio suspenso
  HAL_Delay(10); //Atraso

  sensorWrite(BMI160_CMD, BMI160_CMD_ACC_NORMAL);  //Acelerometro normal mode
  HAL_Delay(80); //Atraso


  /* Configuracao acelerometro
   * ODR = 100Hz, BW = normal
   *The data from the sensor are always sampled with a data rate of 6400 Hz for the gyroscope and
   *1600 Hz for the accelerometer. The data are filtered to an output data rate configured in the
   *Register (0x40) ACC_CONF and Register (0x42) GYR_CONF for accelerometer and gyroscope,
   *respectively. The data processing implements a low pass filter configured in the Register (0x40)
   *ACC_CONF and Register (0x42) GYR_CONF for accelerometer and gyroscope, respectively. In
   *addition further down sampling for the interrupt engines and the FIFO is possible and configured
   *in the Register (0x45) FIFO_DOWNS. This down sampling discards data frames.
   *The sensor time is synchronized with the update of the data register. Synchronization is a purely
   *digital statement.
   *The output data rate in Hz is give by 100/(2^(8-acc_odr)). The 4 least significant bits
   *0x21 = 25/32 Hz  -  0x25 =  25/2 Hz  - 0x29 =  200 Hz
   *0x22 = 25/16 Hz  -  0x26 =  25   Hz  - 0x2A =  400 Hz
   *0x23 = 25/8  Hz  -  0x27 =  50   Hz  - 0x2B =  800 Hz
   *0x24 = 25/4  Hz  -  0x28 = 100   Hz  - 0x2C = 1600 Hz
   */
  sensorWrite(BMI160_ACC_CONF, 0x2C);
  HAL_Delay(5); //Atraso

  /* Range acelerometro ±2g
   *acc_range<3:0>: Selection of accelerometer g-range: The 4 least significant bits
   *'0b0011' > ±2g range;
   *'0b0101' > ±4g range;
   *'0b1000' > ±8g range;
  */
  sensorWrite(BMI160_ACC_RANGE, 0x03);
  HAL_Delay(5); //Atraso

  //Map Data Ready -> INT1 */
  sensorWrite(BMI160_INT_MAP_1, 0x80); //0x80 = 1000.0000
  HAL_Delay(5); //Atraso

  //Ativa INT1
  sensorWrite(BMI160_INT_OUT_CTRL, 0x0A); // 0x0A= 0000.1010
  HAL_Delay(5); //Atraso

  //Enable Data Ready interrupt */
  sensorWrite(BMI160_INT_EN_1, 0x10); //0x10 = 0001.0000
  HAL_Delay(5); //Atraso
}

//Tratamento de interrupcao de leitura do barramento I2C
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{ static uint16_t contaBuf = 0;   //contador do numero de amostras por buffer
  int16_t ax_raw, ay_raw, az_raw; //dados cru da aceleracao
  float   ax,     ay,     az;     //aceleracao calculada
  if (hi2c->Instance == I2C1)     //verifica se foi da porta I2C contectada ao acelerometro
  {	ax_raw  = (int16_t)(rxData[1]<<8 | rxData[0]); //2 registradores de 8 bits formando ax_raw de 16 bits
    ay_raw  = (int16_t)(rxData[3]<<8 | rxData[2]); //2 registradores de 8 bits formando ay_raw de 16 bits
    az_raw  = (int16_t)(rxData[5]<<8 | rxData[4]); //2 registradores de 8 bits formando az_raw de 16 bits
    ax      = (float)ax_raw / accFator2g;          //converte de valor raw para real
    ay      = (float)ay_raw / accFator2g;          //converte de valor raw para real
    az      = (float)az_raw / accFator2g;          //converte de valor raw para real
    if (AXIS_NUMBER == 1)                          //verifica se sera trabalhado com 1 eixo
    {  input_signal[contaBuf] = ay;                //buffer com sinal de entrada para o NanoEdge, com 1 eixo
    }
    if (AXIS_NUMBER == 3)                          //verifica se sera trabalhado com 3 eixo
    {  input_signal[contaBuf * AXIS_NUMBER] = ax;     //buffer com sinal de entrada para o NanoEdge, com 3 eixos
       input_signal[contaBuf * AXIS_NUMBER + 1] = ay; //buffer com sinal de entrada para o NanoEdge, com 3 eixos
       input_signal[contaBuf * AXIS_NUMBER + 2] = az; //buffer com sinal de entrada para o NanoEdge, com 3 eixos
    }
    contaBuf++;                    //incrementa o numero de amostras para o buffer
    if (contaBuf >= SIGNAL_LENGTH) //verifica se atingiu o numero de amostras armazenadas de um buffer
    { newBuffer = 1;               //indica novo buffer disponivel e nao pegar novas amostras em HAL_GPIO_EXTI_Callback
      contaBuf  = 0;               //inicia contador de amostras do buffer
    }
  }
}

//Tratamento de interrupcao externa
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{ if ((GPIO_Pin == accInt_Pin) && (newBuffer == 0)) //Verifica se foi interrupcao do acelerometro e se deve realizar leitura de nova amostra
  {	//Leitura do I2C utilizando DMA.
	HAL_I2C_Mem_Read_DMA(&hi2c1, BMI160_ADDR, BMI160_DATA_START, I2C_MEMADD_SIZE_8BIT, rxData, sizeof(rxData));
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
  MX_DMA_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Initialize led */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint16_t contLearning;      //contador do numero de sinais de treino
  uint8_t  bmiStatus;         //armazena estado do BMI160
  uint8_t  accMode;           //modo de operacao configurado do acelerometro
  uint8_t  gyrMode;           //modo de operacao configurado do giroscopio
  uint8_t  similarity;        //armazena resultado da inferencia
  bool     use_pretrained;    //true para modelo pretreinado, false para treinamento no sistema embarcado
  enum neai_state error_code; //armazena status na inicializacao do NanoEdge

  //inicializa e verifica status do BMI160
  bmi160Init();   //inicializa BMI160
  HAL_Delay(500); //atraso
  sensorRead(0x03, &bmiStatus, 1);   //ler registrador de status do BMI160
  accMode = (bmiStatus >> 4) & 0x03; //modo de operacao configurado do acelerometro
  gyrMode = (bmiStatus >> 2) & 0x03; //modo de operacao configurado do giroscopio
  printf("eixos    = %d.    amostras = %d.\r\n",AXIS_NUMBER, SIGNAL_LENGTH); //numero de eixos e numero de amostras
  printf("acc_mode = 0x%02X (Esperado 0x01).\r\n",accMode); //modo do acelerometro
  printf("gyr_mode = 0x%02X (Esperado 0x00).\r\n",gyrMode); //modo do giroscopio
  if ((accMode == 0x01) && (gyrMode == 0x00))
  { printf("Acelerometro NORMAL e Giroscopio SUSPEND.\r\n");
  }

  //inicializa e verifica status do NanoEdge
  use_pretrained = false; //true para modelo pretreinado, false para treinamento no sistema embarcado
  error_code     = neai_anomalydetection_init(use_pretrained); //inicializa o NanoEdge
  if(error_code != NEAI_OK) //verifica se ocorreu erro na inicializacao do NanoEdge
  { /* Check the returned error code (cf NanoEdgeAI.h). */
    printf("NanoEdge. error_code = %d", error_code); //envia error_code caso tenha ocorrido erro
  }

  //verifica se necessita e realiza treinamento no sistema embarcado caso necessario
  if(!use_pretrained)
  { printf("Pressione o botao azul para iniciar treinos: %d.\n", LEARNING_ITERATIONS); //envia mensagem
    while(!HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13)); //aguarda botao ser pressionado
    for (contLearning = 0; contLearning < LEARNING_ITERATIONS; contLearning++) //laco de treinamento
    { newBuffer = 0;          //inicia amostragem de novo buffer
      while(newBuffer == 0){} //aguarda novo buffer disponivel
      neai_anomalydetection_learn(input_signal); //treino com o novo buffer
      printf("Treino: %d\n", contLearning + 1);      //envia numero do treino realizado
      HAL_Delay(500); //atraso
    }
  }

  //testes (inferencias)
  printf("Pressione o botao azul para iniciar testes (inferencia).\n"); //envia mensagem
  while(!HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13)); //aguarda botao ser pressionado
  newBuffer = 0; //inicia amostragem de novo buffer
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if(newBuffer == 1)  //verifica se tem novo buffer disponivel
	{ neai_anomalydetection_detect(input_signal, &similarity); //deteccao
	  printf(">S: %d\r\n", similarity);                        //similaridade calculada
	  HAL_Delay(500); //atraso
	  newBuffer = 0;  //inicia amostragem de novo buffer
    }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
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
#ifdef USE_FULL_ASSERT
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
