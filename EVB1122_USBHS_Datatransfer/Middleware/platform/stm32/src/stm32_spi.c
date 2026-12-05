/**
  ******************************************************************************
  * @file    stm32_spi.c
  * @author  iclm team
  * @brief   spi services
  ******************************************************************************
  */
#include "stm32_spi.h"
#include "utilities.h"
#include "dataprocess.h"
#include "rtos.h"
#include "system.h"

uint8_t g_dataRecvBuf[CHANNEL_MAX][DATA_RECV_BUF_SIZE] __ALIGN(4);
volatile uint8_t g_dataRecvFlag[CHANNEL_MAX][DMA_RECV_FLAG_MAX];

#define SPI4_CHANNEL CHANNEL_0
#define SPI1_CHANNEL CHANNEL_1
#define SPI4_RECVBUF_INDEX CHANNEL_1
#define SPI1_RECVBUF_INDEX CHANNEL_0


uint8_t isSingleSPI = 0;

static SPI_HandleTypeDef hspi3;
SPI_HandleTypeDef hspi4;
SPI_HandleTypeDef hspi1;

DMA_HandleTypeDef hdma_spi4_rx;
DMA_HandleTypeDef hdma_spi1_rx;

static uint16_t curSpiFrameLen = 0;
static uint8_t recivedmaData = 0;

uint8_t IsSingleSpiInit()
{
	if(Radar_GetIsDataMerge() ||
        DATA_TYPE_DFFT_PEAK == DataProc_GetRadarDataType())
	{
        return 1;
	}
	else
	{ 
        return 0;
	}    
}

//static void SPI3_Init(void)
//{
//    hspi3.Instance = SPI3;
//    hspi3.Init.Mode = SPI_MODE_SLAVE;
//    hspi3.Init.Direction = SPI_DIRECTION_2LINES;
//    hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
//    hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
//    hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
//    hspi3.Init.NSS = SPI_NSS_HARD_INPUT;
//    hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
//    hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
//    hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
//    hspi3.Init.CRCPolynomial = 10;
//    if (HAL_SPI_Init(&hspi3) != HAL_OK)
//    {
//        RunFailed((uint8_t *)__FILE__, __LINE__);
//    }
//}


//static void SPI1_DeInit(void)
//{
//    if (HAL_SPI_DeInit(&hspi1) != HAL_OK)
//    {
//        RunFailed((uint8_t *)__FILE__, __LINE__);
//    }
//}

//static void SPI3_DeInit(void)
//{
//    if (HAL_SPI_DeInit(&hspi3) != HAL_OK)
//    {
//        RunFailed((uint8_t *)__FILE__, __LINE__);
//    }
//}


void SPI4_Init(void)
{
    hspi4.Instance = SPI4;
    hspi4.Init.Mode = SPI_MODE_SLAVE;
    hspi4.Init.Direction = SPI_DIRECTION_2LINES;
    hspi4.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi4.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi4.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi4.Init.NSS = SPI_NSS_HARD_INPUT;
    hspi4.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi4.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi4.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi4.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi4) != HAL_OK)
    {
        RunFailed((uint8_t *)__FILE__, __LINE__);
    }
}
void SPI1_Init(void)
{
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_SLAVE;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_HARD_INPUT;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        RunFailed((uint8_t *)__FILE__, __LINE__);
    }
}

void SPI3_Config_Init(void)
{
    hspi3.Instance = SPI3;
    hspi3.Init.Mode = SPI_MODE_MASTER;
    hspi3.Init.Direction = SPI_DIRECTION_2LINES;
    hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi3.Init.NSS = SPI_NSS_HARD_OUTPUT;
    hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;    
    hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi3.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi3) != HAL_OK)
    {
        RunFailed((uint8_t *)__FILE__, __LINE__);
    }
}

void SPI4_DeInit(void)
{
    if (HAL_SPI_DeInit(&hspi4) != HAL_OK)
    {
        RunFailed((uint8_t *)__FILE__, __LINE__);
    }
}
void SPI1_DeInit(void)
{
    if (HAL_SPI_DeInit(&hspi1) != HAL_OK)
    {
        RunFailed((uint8_t *)__FILE__, __LINE__);
    }
}


void HAL_SPI_MspInit(SPI_HandleTypeDef* spiHandle)
{

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    if(spiHandle->Instance==SPI3)
    {
        __HAL_RCC_SPI3_CLK_ENABLE();
        
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();
        /**SPI3 GPIO Configuration
        PA15     ------> SPI3_NSS
        PC10     ------> SPI3_SCK
        PC11     ------> SPI3_MISO
        PC12     ------> SPI3_MOSI
        */
        GPIO_InitStruct.Pin = GPIO_PIN_15;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_PULLUP;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_PULLUP;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
        HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    }
    else if(spiHandle->Instance==SPI4) {
        __HAL_RCC_SPI4_CLK_ENABLE();
        __HAL_RCC_GPIOE_CLK_ENABLE();
 
        /**SPI4 GPIO Configuration    
        PE11     ------> SPI4_NSS
        PE12     ------> SPI4_SCK
        PE13     ------> SPI4_MISO
        PE14     ------> SPI4_MOSI 
        */
        GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF5_SPI4;
        HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

        __HAL_RCC_DMA2_CLK_ENABLE();        
        hdma_spi4_rx.Instance = DMA2_Stream3;
        hdma_spi4_rx.Init.Channel = DMA_CHANNEL_5;
        hdma_spi4_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
        hdma_spi4_rx.Init.PeriphInc = DMA_PINC_DISABLE;
        hdma_spi4_rx.Init.MemInc = DMA_MINC_ENABLE;
        hdma_spi4_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
        hdma_spi4_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
        hdma_spi4_rx.Init.Mode = DMA_CIRCULAR;
        hdma_spi4_rx.Init.Priority = DMA_PRIORITY_HIGH;
        hdma_spi4_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
        if (HAL_DMA_Init(&hdma_spi4_rx) != HAL_OK)
        {
            RunFailed((uint8_t *)__FILE__, __LINE__);
        }

        __HAL_LINKDMA(spiHandle,hdmarx,hdma_spi4_rx);
        HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
    }
    else if(spiHandle->Instance==SPI1) {
        __HAL_RCC_SPI1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
 
        /**SPI1 GPIO Configuration    
        PA4     ------> SPI1_NSS
        PB3     ------> SPI1_SCK
        PB4     ------> SPI1_MISO
        PA7     ------> SPI1_MOSI 
        */
        GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_7;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
        
        GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

        __HAL_RCC_DMA2_CLK_ENABLE();        
        hdma_spi1_rx.Instance = DMA2_Stream0;
        hdma_spi1_rx.Init.Channel = DMA_CHANNEL_3;
        hdma_spi1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
        hdma_spi1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
        hdma_spi1_rx.Init.MemInc = DMA_MINC_ENABLE;
        hdma_spi1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
        hdma_spi1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
        hdma_spi1_rx.Init.Mode = DMA_CIRCULAR;
        hdma_spi1_rx.Init.Priority = DMA_PRIORITY_HIGH;
        hdma_spi1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
        if (HAL_DMA_Init(&hdma_spi1_rx) != HAL_OK)
        {
            RunFailed((uint8_t *)__FILE__, __LINE__);
        }

        __HAL_LINKDMA(spiHandle,hdmarx,hdma_spi1_rx);
        HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
    }
}

void HAL_SPI_MspDeInit(SPI_HandleTypeDef* spiHandle)
{

    if(spiHandle->Instance==SPI1)
    {
        __HAL_RCC_SPI1_CLK_DISABLE();
            
        HAL_GPIO_DeInit(GPIOA, GPIO_PIN_4|GPIO_PIN_7);
        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_3|GPIO_PIN_4);
            
        if (HAL_DMA_DeInit(spiHandle->hdmarx) != HAL_OK)
        {
            RunFailed((uint8_t *)__FILE__, __LINE__);
        }
    }
    else if(spiHandle->Instance==SPI4)
    {
        __HAL_RCC_SPI4_CLK_DISABLE();
        /**SPI4 GPIO Configuration    
        PE11     ------> SPI4_NSS
        PE12     ------> SPI4_SCK
        PE13     ------> SPI4_MISO
        PE14     ------> SPI4_MOSI 
        */
        HAL_GPIO_DeInit(GPIOE, GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14);
        if (HAL_DMA_DeInit(spiHandle->hdmarx) != HAL_OK)
        {

            RunFailed((uint8_t *)__FILE__, __LINE__);
        }
    }
} 


//static void SPI1_DMA_XferCplt(DMA_HandleTypeDef *hdma)
//{
//	if(!recivedmaData)
//	{
//		return;
//	}
//    
//    if (g_dataRecvFlag[CHANNEL_1][DMA_RECV_FLAG_MEM_1])
//    {
//        Indicator_RadarDataRecvOverFlow();
//    }
//    g_dataRecvFlag[CHANNEL_1][DMA_RECV_FLAG_MEM_0] = 1;
//}
static void SPI1_DMA_XferCplt(DMA_HandleTypeDef *hdma)
{
	if(!recivedmaData)
	{
		return;
	}
	RADAR_DATA_T radarData;
    uint8_t startPos = sysPara.useMcuPackWrapper? SPI_FRAME_WRAPPER_SHIFT:0;
    
    if (g_dataRecvFlag[SPI1_CHANNEL][DMA_RECV_FLAG_MEM_1])
    {
        Indicator_RadarDataRecvOverFlow();
    }
    g_dataRecvFlag[SPI1_CHANNEL][DMA_RECV_FLAG_MEM_0] = 1;
    radarData.buf = (uint8_t *)&g_dataRecvBuf[SPI1_RECVBUF_INDEX][startPos];  /* skip the first 8 bytes */

    radarData.len = curSpiFrameLen;
    radarData.dmaFlag = DMA_RECV_FLAG_MEM_0;
    
    DataProc_Send2RadarDataQueue(SPI1_CHANNEL, &radarData);
}

static void SPI1_DMA_XferM1Cplt(DMA_HandleTypeDef *hdma)
{
    if(!recivedmaData)
    {
        return;
    }
    RADAR_DATA_T radarData;
    uint8_t startPos = sysPara.useMcuPackWrapper? SPI_FRAME_WRAPPER_SHIFT:0;
    
    if (g_dataRecvFlag[SPI1_CHANNEL][DMA_RECV_FLAG_MEM_0])
    {
        Indicator_RadarDataRecvOverFlow();
    }
    g_dataRecvFlag[SPI1_CHANNEL][DMA_RECV_FLAG_MEM_1] = 1;
    
    radarData.buf = &(g_dataRecvBuf[SPI1_RECVBUF_INDEX][curSpiFrameLen+startPos]);

    radarData.len = curSpiFrameLen;
    radarData.dmaFlag = DMA_RECV_FLAG_MEM_1;
    
//    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET);
    
    DataProc_Send2RadarDataQueue(SPI1_CHANNEL, &radarData); 
}

static void SPI1_DMA_ErrorCallback(DMA_HandleTypeDef *hdma)
{
    SPI_HandleTypeDef*  hspi = (SPI_HandleTypeDef *)(hdma->Parent);
    if (hspi->ErrorCode != HAL_DMA_ERROR_FE) 
    {
        hspi->State = HAL_SPI_STATE_READY;
    }
    
    HAL_SPI_ErrorCallback(hspi);
} 


static void SPI4_DMA_XferCplt(DMA_HandleTypeDef *hdma)
{
    if(!recivedmaData)
    {
        return;
    }
    RADAR_DATA_T radarData;
    uint8_t startPos = sysPara.useMcuPackWrapper? SPI_FRAME_WRAPPER_SHIFT:0;
    
    if (g_dataRecvFlag[SPI4_CHANNEL][DMA_RECV_FLAG_MEM_1])
    {
        Indicator_RadarDataRecvOverFlow();
    }
    g_dataRecvFlag[SPI4_CHANNEL][DMA_RECV_FLAG_MEM_0] = 1;

    radarData.buf = &g_dataRecvBuf[SPI4_RECVBUF_INDEX][startPos];

    radarData.len = curSpiFrameLen;
    radarData.dmaFlag = DMA_RECV_FLAG_MEM_0;
        
    DataProc_Send2RadarDataQueue(SPI4_CHANNEL, &radarData); 
}

static void SPI4_DMA_XferM1Cplt(DMA_HandleTypeDef *hdma)
{
    if(!recivedmaData)
    {
        return;
    }
    RADAR_DATA_T radarData;
    uint8_t startPos = sysPara.useMcuPackWrapper? SPI_FRAME_WRAPPER_SHIFT:0;

    if (g_dataRecvFlag[SPI4_CHANNEL][DMA_RECV_FLAG_MEM_0])
    {
        Indicator_RadarDataRecvOverFlow();
    }
    g_dataRecvFlag[SPI4_CHANNEL][DMA_RECV_FLAG_MEM_1] = 1;
    radarData.buf = &(g_dataRecvBuf[SPI4_RECVBUF_INDEX][curSpiFrameLen+startPos]);

    radarData.len = curSpiFrameLen;
    radarData.dmaFlag = DMA_RECV_FLAG_MEM_1;
    
//    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET);

    DataProc_Send2RadarDataQueue(SPI4_CHANNEL, &radarData); 
}

static void SPI4_DMA_ErrorCallback(DMA_HandleTypeDef *hdma)
{
    SPI_HandleTypeDef*  hspi = (SPI_HandleTypeDef *)(hdma->Parent);
    if (hspi->ErrorCode != HAL_DMA_ERROR_FE) 
    {
        hspi->State = HAL_SPI_STATE_READY;
    }
    
    HAL_SPI_ErrorCallback(hspi);
} 



static void SPI_DMA_Enable(uint16_t bufSize)
{
    uint32_t srcAddr = 0;
    uint8_t startPos = sysPara.useMcuPackWrapper? SPI_FRAME_WRAPPER_SHIFT:0;
    
    if (bufSize > (DATA_RECV_BUF_SIZE >> 1))
    {
        RunFailed((uint8_t *)__FILE__, __LINE__);
    }

    /*==============================SPI1==================================*/		

    hspi1.hdmarx->XferCpltCallback = SPI1_DMA_XferCplt;
    hspi1.hdmarx->XferM1CpltCallback = SPI1_DMA_XferM1Cplt;
    hspi1.hdmarx->XferErrorCallback = SPI1_DMA_ErrorCallback;

    srcAddr = (uint32_t)&(hspi1.Instance->DR);
    __HAL_UNLOCK(hspi1.hdmarx);

    if (HAL_DMAEx_MultiBufferStart_IT(hspi1.hdmarx, srcAddr, 
        (uint32_t)&g_dataRecvBuf[SPI1_RECVBUF_INDEX][startPos], (uint32_t)&(g_dataRecvBuf[SPI1_RECVBUF_INDEX][bufSize+startPos]),
        (uint32_t)bufSize) != HAL_OK) 
    {
        RunFailed((uint8_t *)__FILE__, __LINE__);
    }

    if((hspi1.Instance->CR1 &SPI_CR1_SPE) != SPI_CR1_SPE)
    {
        __HAL_SPI_ENABLE(&hspi1);
    }

    SET_BIT(hspi1.Instance->CR2, SPI_CR2_ERRIE);
    SET_BIT(hspi1.Instance->CR2, SPI_CR2_RXDMAEN); 


    /*===============================SPI4=================================*/		
    hspi4.hdmarx->XferCpltCallback = SPI4_DMA_XferCplt;
    hspi4.hdmarx->XferM1CpltCallback = SPI4_DMA_XferM1Cplt;
    hspi4.hdmarx->XferErrorCallback = SPI4_DMA_ErrorCallback;
    srcAddr = (uint32_t)&(hspi4.Instance->DR);

    __HAL_UNLOCK(hspi4.hdmarx);

    if (HAL_DMAEx_MultiBufferStart_IT(hspi4.hdmarx, srcAddr, 
        (uint32_t)&g_dataRecvBuf[SPI4_RECVBUF_INDEX][startPos], (uint32_t)&(g_dataRecvBuf[SPI4_RECVBUF_INDEX][bufSize+startPos]),
        (uint32_t)bufSize) != HAL_OK) 
    {
        RunFailed((uint8_t *)__FILE__, __LINE__);
    }

    if((hspi4.Instance->CR1 &SPI_CR1_SPE) != SPI_CR1_SPE)
    {
        __HAL_SPI_ENABLE(&hspi4);
    }
 
    SET_BIT(hspi4.Instance->CR2, SPI_CR2_ERRIE);
    SET_BIT(hspi4.Instance->CR2, SPI_CR2_RXDMAEN); 
}



static void SPI_ResetBuffer(SPI_HandleTypeDef *hspi)
{
    while(1)
    {
        uint8_t uTemp = 0;
        if (__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_RXNE))
        {
            uTemp = *(__IO uint8_t *)hspi->Instance->DR;
        }
        else
        {
            break;
        }
    }
}

void SPI_Init(uint16_t dmaBufLen)
{ 
    curSpiFrameLen = dmaBufLen >> 1;

    SPI1_Init();
    SPI4_Init();  

    SPI_DMA_Enable(curSpiFrameLen);
    recivedmaData = 1;
}

void SPI_DeInit(void)
{
    recivedmaData = 0;

    SPI1_DeInit(); 
    SPI4_DeInit(); 

}

HAL_StatusTypeDef SPI3_Write(uint16_t devAddr, uint8_t regAddr, uint16_t regVal)
{
    HAL_StatusTypeDef result = HAL_OK;
    uint8_t tempData[3];
    tempData[0] = regAddr;
    tempData[1] = ((regVal & 0xff00)>> 8);
    tempData[2] = (regVal & 0xff);
    result = HAL_SPI_Transmit(&hspi3, (uint8_t*)tempData, 3, 5000);
    return result;
}

HAL_StatusTypeDef SPI3_Read(uint16_t devAddr, uint8_t regAddr, uint16_t* regVal)
{  
    HAL_StatusTypeDef result = HAL_OK;
    uint8_t tempData[3];
    tempData[0] = (regAddr | 0x80);
    tempData[1] = 0;
    tempData[2] = 0;
    result = HAL_SPI_Receive(&hspi3, (uint8_t*)&tempData, 3, 5000);
    *regVal = ((tempData[1] << 8) | tempData[2]);
    return result;
}

