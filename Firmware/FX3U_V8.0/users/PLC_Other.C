/********************************************************/
// CPUÐèÒª£ºSTM32F103--RAMÄÚ´æ²»Ð¡ÓÚ64K	FlashÄÚ´æ²»Ð¡ÓÚ128K
// ±¾´úÂëÒÑÔÚSTM32F103RDT6¡¢VET6²âÊÔÍ¨¹ý

/********************************************************/

#include "stm32f10x.h"
#include "stm32f10x_flash.h"
#include <stdio.h>
//#include <stdlib.h>
//#include <math.h>
#include <string.h>

#include "PLC_Dialogue.h"
#include "plc_conf.h"

/* 
¬ÈíÔª¼þ¼þ±£³Ö£¬
±¬MÊÇ´ÓM500¿ªÊ¼£¬ÊýÁ¿524£» DÊÇ´ÓD200,ÊýÁ¿7800
*/

#define M_SAVE_NUM    64  // 1024 =64*32
#define M_SAVE_START  (0x0080 + 32)  // 512 =32*16£¬M512¿ªÊ¼£¬ÊýÁ¿1024
#define M_SAVE_END    (M_SAVE_START + M_SAVE_NUM)

#define C_SAVE_NUM    100
#define C_SAVE_START  (0x0500 + 100)   // C100¿ªÊ¼£¬ÊýÁ¿100
#define C_SAVE_END    (C_SAVE_START + C_SAVE_NUM)

/* µ±Ç°Öµ£¬1ms»ýËãT246~T249,100ms»ýËãT250~T255*/
#define T_SAVE_NUM    10
#define T_SAVE_START  (0x0800 + 246)   // T246¿ªÊ¼£¬ÊýÁ¿10
#define T_SAVE_END    (T_SAVE_START + T_SAVE_NUM)

#define D_SAVE_NUM    400          
#define D_SAVE_START  (0x1000 + 200)   // D200¿ªÊ¼£¬ÊýÁ¿400
#define D_SAVE_END    (D_SAVE_START + D_SAVE_NUM)

#define TOTAL_NUM     (M_SAVE_NUM + C_SAVE_NUM + T_SAVE_NUM + D_SAVE_NUM)

extern u16 prog_write_buffer[2050];

extern const u16 *PLC_Addr; //µØÖ·²é±íÖ¸Õë
extern const u8  plc_programCodeBuf[]; //PLC³ÌÐò´¢´æ¿é



//void PLC_SaveKeepData(void);
void Flash_WriteKeepData_Backup(void);
/***********************************************
  º¯Êý¹¦ÄÜ£ºPLCÍ¨ÐÅ´íÎó´¦Àí³ÌÐò
  D8063,M8063=Á´½Ó,Í¨ÐÅ´íÎó
  0000=ÎÞÒì³£;
  6301=ÆæÅ¼¼ìÑé´íÎó
  6302=Í¨ÐÅ×Ö·û´íÎó
  6303=Í¨ÐÅºÍÐ£Ñé³ö´í
  6304=Êý¾Ý¸ñÊ½´íÎó
  6305=Ö¸Áî´íÎó
***********************************************/
void PLC_COMM_ERROR(u16 err_id)
{
	if(err_id!=0)PLC_BIT_ON(M8063);//³ö´í±êÖ¾ 
		D8063=err_id;
}


/*
Á¬ÐøÀÛ¼Æ´óÓÚ10¸ö0xFFFFÔòÊÓÎªÎÞÐ§Êý¾Ý
*/
int8_t IsDataInvalid (const uint16_t* buf,uint32_t size,uint16_t data)
{
   int8_t ret=0;
   uint32_t i=0;
   uint8_t cnt =0;
   if(buf == NULL)
			return -1;   
   for(i = 0; i< size; i++)
   {
      if(buf[i] == data)
      {
				 if(10 < (cnt++)) // Á¬ÐøÀÛ¼Æ´óÓÚ10¸ö0xFFFFÔòÊÓÎªÎÞÐ§Êý¾Ý
				 {
           ret =1;
           break;
				 }
      }
			else
			{
				 cnt =0;
			}
   }
   return ret;
}



FLASH_Status Flash_EraseProgramPage( uint8_t startPage, uint8_t pageNum)
{
	uint8_t i;

	volatile FLASH_Status status = FLASH_COMPLETE;
	volatile uint32_t WRPR_Value = 0xFFFFFFFF, ProtectedPages = 0x0;
  
	FLASH_Unlock();						                          // ½âËø 
  WRPR_Value = FLASH_GetWriteProtectionOptionByte();  // ·µ»ØFLASHÐ´±£»¤Ñ¡Ïî×Ö½ÚµÄÖµ
  ProtectedPages = WRPR_Value & 0xFFFF0000;
  if (ProtectedPages == 0x00)	                        // Ò³ÃæÐ´±£»¤
  {
    status = FLASH_EraseOptionBytes();                // ²Á³ýFLASHÑ¡Ïî×Ö½Ú£¬·µ»Ø²Á³ý²Ù×÷×´Ì¬
    NVIC_SystemReset();                               // ×öÁËÐÞ¸Ä£¬µ÷ÓÃµÄÊÇCMSISµÄº¯Êý
  }
	// Çå³ýFLASH´ý´¦Àí±êÖ¾Î»
  FLASH_ClearFlag(FLASH_FLAG_BSY |FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
  // ¸ù¾ÝÊµ¼Ê´óÐ¡²Á³ýFlash 
	for(i=startPage; (i<(startPage + pageNum)) && (status==FLASH_COMPLETE); i++)
	{
    status = FLASH_ErasePage(STM32_FLASH_BASE +  FLASH_PAGE_SIZE * i);  // ²Á³ýÒ»¸öFLASHÒ³Ãæ
//		IWDG_ReloadCounter();                                             // Î¹¹·
	}
	FLASH_Lock();                                       // ÉÏËø
	return status;
}

/* 531ÐÞ¸Ä£¬µôµç±£³ÖµÄÈíÔª¼þ*/
void Flash_WriteKeepData(void)
{ 
	uint16_t i;
	uint32_t appoint_address;	
	
	u32 writeFlashCnt =0; 
	
	/* ÏÈ¶Á³öÐ´Flash´ÎÊý */
	memcpy(&writeFlashCnt,(uint16_t *)WR_FLASH_CNT_ADDR,4); 
	if(writeFlashCnt == 0xFFFFFFFF)
		writeFlashCnt =0;  
	writeFlashCnt ++;	
	
  Flash_EraseProgramPage(KEEP_DATA_PAGE,1); // éß³ý£¬0421×¢£¬ÉÏµçÒÑ×ö¹ý²Á³ý´¦Àí
	FLASH_Unlock();	// flash¹Ø±Õ±£»¤
	
	// Ð´ÈëÐ´Flash´ÎÊý
	FLASH_ProgramWord(WR_FLASH_CNT_ADDR,writeFlashCnt); 
	
	// ÈíÔª¼þÖµÐ´Èë
	for(i =0;i < TOTAL_NUM;i++) // ²Ù×÷Îª16bit
	{
		appoint_address = KEEP_DATA_ADDR + i*2; // ÆðÊ¼µØÖ·¼ÓÉÏ¿éµÄÐ¡µØÖ·,µÈÓÚÄ¿±êÎ»ÖÃ 
		FLASH_ProgramHalfWord(appoint_address,prog_write_buffer[i]); // µÈ´ý³ÌÐòÐ´Èë½áÊø
	}
	FLASH_Lock();	// ½áÊø³ÌÐòÐ´Èë¿ªÆôflash±£»¤
}



/* ´«ÈË¼Ç£¬20180318ÐÞ¸Ä£¬±¸·Ý±£³ÖµÄÈíÔª¼þ*/
void Flash_WriteKeepData_Backup(void)
{ 
	uint16_t i;
	uint32_t appoint_address;	
	
	u32 writeFlashCnt =0; 
	
	/* ÏÈ¶Á³öÐ´Flash´ÎÊý */
	memcpy(&writeFlashCnt,(uint16_t *)WR_FLASH_CNT_BACKUP_ADDR,4); 
	if(writeFlashCnt == 0xFFFFFFFF)
		writeFlashCnt =0;  
	writeFlashCnt ++;	
	
  Flash_EraseProgramPage(KEEP_DATA_BACKUP_PAGE,1); // éß³ý	
	FLASH_Unlock();	// flash¹Ø±Õ±£»¤
	
	// Ð´ÈëÐ´Flash´ÎÊý
	FLASH_ProgramWord(WR_FLASH_CNT_BACKUP_ADDR,writeFlashCnt); 
	
	// ÈíÔª¼þÖµÐ´Èë
	for(i =0;i < TOTAL_NUM;i++) // ²Ù×÷Îª16bit
	{
		appoint_address = KEEP_DATA_BACKUP_ADDR + i*2; // ÆðÊ¼µØÖ·¼ÓÉÏ¿éµÄÐ¡µØÖ·,µÈÓÚÄ¿±êÎ»ÖÃ 
		FLASH_ProgramHalfWord(appoint_address,prog_write_buffer[i]); // µÈ´ý³ÌÐòÐ´Èë½áÊø
	}
	FLASH_Lock();	// ½áÊø³ÌÐòÐ´Èë¿ªÆôflash±£»¤
}

// ´ÓFlashÖÐ¶ÁÈ¡µôµçÊý¾Ý¼´±£³ÖÊý¾Ý
// ±¸×¢£ºmemcpyÓÉsrcÖ¸ÏòµØÖ·ÎªÆðÊ¼µØÖ·µÄÁ¬Ðøn¸ö×Ö½ÚµÄÊý¾Ý¸´ÖÆµ½ÒÔdestinÖ¸ÏòµØÖ·ÎªÆðÊ¼µØÖ·µÄ¿Õ¼äÄÚ¡£
void Flash_ReadKeepData(void) 
{ 
	u16 index=0;
	memcpy(prog_write_buffer,(uint16_t *)KEEP_DATA_ADDR, TOTAL_NUM << 1); 
	
	/* D¼Ä´æÆ÷ÊýÖµÓÐÐ§ÐÔÅÐ¶Ï£¬ÒÀ¾ÝÊÇÁ¬Ðøn¸ö¼Ä´æÆ÷Öµ¶¼Îª0xFFFFÊ±ÔòÎªÎÞÐ§Öµ */
	index = M_SAVE_NUM + C_SAVE_NUM + T_SAVE_NUM;  // 64 + 100 + 10
	
	if(IsDataInvalid((uint16_t *)&prog_write_buffer[index], TOTAL_NUM << 1, 0xFFFF)==1)  
	{// Èç¹ûÊý¾Ý±£³ÖÇøµÄÊý¾Ý¶¼Îª0xFF,ÊÓÎªÎÞÐ§Êý¾Ý
			// »ñÈ¡±¸·ÝÈíÔª¼þÊý¾Ý				
			memcpy((uint16_t *)prog_write_buffer,(uint16_t *)KEEP_DATA_BACKUP_ADDR, TOTAL_NUM << 1);
			if(IsDataInvalid((uint16_t *)&prog_write_buffer[index], TOTAL_NUM << 1, 0xFFFF) == 1) 
			{
					memset((uint16_t *)prog_write_buffer,0, TOTAL_NUM << 1); // ÇåÁã
//				  Flash_WriteKeepData();
//				  Flash_WriteKeepData_Backup();			 
			}  
	}
	else
	{ 	
		 // ÓÐÐ§Ê±£¬±¸·Ý±£³ÖÈíÔª¼þ		
		 if(memcmp((uint16_t *)KEEP_DATA_ADDR,(uint16_t *)KEEP_DATA_BACKUP_ADDR,TOTAL_NUM << 1) !=0) 	
        Flash_WriteKeepData_Backup();			 
	}			
}

/***********************************************
  º¯Êý¹¦ÄÜ£º±£´æ¶ÏµçÊý¾Ý
  ±¸×¢£º´«ÈË¼Ç,20170713ÐÞ¸´
***********************************************/
void PLC_SaveKeepData(void)                                                  
{  
	u16 i=0,backup_addr; 
	
	for(backup_addr = M_SAVE_START;backup_addr < M_SAVE_END;backup_addr++) 
		prog_write_buffer[i] =plc_16BitBuf[backup_addr],i++;
	
	for(backup_addr = C_SAVE_START;backup_addr < C_SAVE_END;backup_addr++)
		prog_write_buffer[i] =plc_16BitBuf[backup_addr],i++;
	
	for(backup_addr = T_SAVE_START;backup_addr< T_SAVE_END;backup_addr++) 
		prog_write_buffer[i] =plc_16BitBuf[backup_addr],i++;
	
	for(backup_addr = D_SAVE_START;backup_addr < D_SAVE_END;backup_addr++)
		prog_write_buffer[i] =plc_16BitBuf[backup_addr],i++;

	Flash_WriteKeepData();
}

/***********************************************
  º¯Êý¹¦ÄÜ£º¶ÁÈ¡¶ÏµçÊý¾Ý
  ±¸×¢£º´«ÈË¼Ç,20170713ÐÞ¸´
***********************************************/
void PLC_ReadKeepData(void)                                                
{ 
	u16 i=0,backup_addr;
	Flash_ReadKeepData();
	
	for(backup_addr = M_SAVE_START;backup_addr < M_SAVE_END;backup_addr++)
		plc_16BitBuf[backup_addr] =prog_write_buffer[i],i++;
	
	for(backup_addr = C_SAVE_START;backup_addr < C_SAVE_END;backup_addr++)
		plc_16BitBuf[backup_addr] =prog_write_buffer[i],i++;
	
	for(backup_addr = T_SAVE_START;backup_addr < T_SAVE_END;backup_addr++)
		plc_16BitBuf[backup_addr] =prog_write_buffer[i],i++;
	
	for(backup_addr = D_SAVE_START;backup_addr < D_SAVE_END;backup_addr++)
		plc_16BitBuf[backup_addr] =prog_write_buffer[i],i++;
}

/***********************************************
  º¯Êý¹¦ÄÜ£º¶ÁÈ¡¶ÏµçÊý¾Ý
  ±¸×¢£º´«ÈË¼Ç,20170713ÐÞ¸´
***********************************************/
void RST_T_D_C_M_data(void)	
{ 
	u16 i;
	for(i = 0x0080;i < (0x0080 + 96);i++)	// M0-M1535
	{
		if((i < M_SAVE_START) || (i > M_SAVE_END))
			plc_16BitBuf[i]=0;
	}
	
	for(i = 0x0500;i <(0x0500 + 256);i++) // C0-C256
	{
		if((i < C_SAVE_START) || (i > C_SAVE_END))
			 plc_16BitBuf[i]=0;
	}
	
	for(i = 0x0800;i < (0x0800 + 256);i++) // T0-T256
	{
		if((i < T_SAVE_START) || (i > T_SAVE_END))
		  plc_16BitBuf[i]=0;
	}
	
	for(i = 0x1000;i <(0x1000 + 8000);i++) // D0000-D8000  0X1000--0X2F40
	{
		if((i < D_SAVE_START) || (i > D_SAVE_END)) 
			plc_16BitBuf[i]=0;
	}
}


//// ´«ÈË¼Ç£¬20170512ÐÂÔö,´ýµ÷ÊÔ
//u8 Y0_H_OE,Y1_H_OE;
//u16 PWM_Y0_ON_TIMER,PWM_Y0_CYCLE,PWM_Y0_COUNT;
//u16 PWM_Y1_ON_TIMER,PWM_Y1_CYCLE,PWM_Y1_COUNT;
//u8  PLSY_Y0_CCW,PLSY_Y1_CCW;
//u32 PLSY_Y0_COUNT,PLSY_Y1_COUNT;

////Î´Ê¹ÓÃ
//void PLC_PWM_RUN(u16 pwm_width,u16 pwm_cycle,u16 y_num)
//{
//		if (y_num==0x0500)
//		{
//				if((pwm_width < pwm_cycle) && (Y0_H_OE == 0))
//				{
//						Y0_H_OE=1;
//						PWM_Y0_ON_TIMER=pwm_width;
//						PWM_Y0_CYCLE=pwm_cycle;
////						TIM3_Configuration_1ms(); // µ½Ê±Òª²¹ÉÏ£¡
////						TIM3_NVIC_Configuration_en(); // ºÁÃëµÄPWM  µ½Ê±Òª²¹ÉÏ£¡
//						return;
//				}
//		}
//		else if(y_num==0x0501)
//		{
//				if(pwm_width < pwm_cycle && Y1_H_OE == 0)
//				{
//						Y1_H_OE=1;
//						PWM_Y1_ON_TIMER=pwm_width;
//						PWM_Y1_CYCLE=pwm_cycle;
//						// TIM3_Configuration_1ms(); // µ½Ê±Òª²¹ÉÏ£¡
//						// TIM3_NVIC_Configuration_en(); // ºÁÃëµÄPWM  µ½Ê±Òª²¹ÉÏ£¡
//						//  NVIC_EnableIRQ(TIM3_IRQn);
//						return;
//				}
//		}
//}

//// ´«ÈË¼Ç£¬20170512ÐÂÔö,´ýµ÷ÊÔ
////Î´Ê¹ÓÃ
//void PLC_PWM_STOP(u16 y_num)
//{
//		if (y_num == 0x0500 && Y0_H_OE == 1)
//		{
//				Y0_H_OE = 3;
////				TIM3_NVIC_Configuration_dis();   //µ½Ê±Òª²¹ÉÏ
//				PLC_BIT_OFF(0x0500);
//				Y0_H_OE=0;
//				return;
//		}
//		else if(y_num==0x0501 && Y1_H_OE == 1)
//		{
//				Y1_H_OE=3;
//				PLC_BIT_OFF(0x0501);
//				PLC_BIT_OFF(0x0501);
//				// Y1_H_OE=0;
//				return;
//		}
//}

//// ´«ÈË¼Ç£¬20170512ÐÂÔö,´ýµ÷ÊÔ
////Î´Ê¹ÓÃ
//void PLC_PLSY_RUN(u32 PLSY_Frequency,u32 PLSY_Count,u16 Y_num)
//{
//		if (Y_num == 0x0500)
//		{
//				if(Y0_H_OE == 0)
//				{
//						Y0_H_OE=2;
//						PLSY_Y0_COUNT=PLSY_Count;
//						if(PLSY_Frequency == 0)
//								PLSY_Frequency = 2;
//						else if(PLSY_Frequency > 20000)
//								PLSY_Frequency=20000;
//						//		TIM3_Configuration(PLSY_Frequency);   µ½Ê±Òª²¹ÉÏ
//						//		TIM3_NVIC_Configuration_en();         µ½Ê±Òª²¹ÉÏ
//				}
//				if(PLSY_Count==0)
//						PLSY_Y0_COUNT = 0x1000000;
//				if(PLSY_Count!=0&&PLSY_Y0_COUNT==0)
//						PLC_BIT_ON(M8029);
//				return;
//		}
//		else if(Y_num==0x0501)//ÁíÒ»¸ö¶¨Ê±Æ÷
//		{
//				if(Y1_H_OE==0)
//				{
//						Y1_H_OE=2;
//						PLSY_Y1_COUNT=PLSY_Count;
//						if(PLSY_Frequency == 0)
//								PLSY_Frequency = 2;
//						else if(PLSY_Frequency > 20000)
//								PLSY_Frequency = 20000;	
//						// NVIC_EnableIRQ(TIM3_IRQn);
//				}
//				
//				if(PLSY_Count == 0)
//						PLSY_Y1_COUNT=0x1000000;
//				if((PLSY_Count!=0) && (PLSY_Y1_COUNT ==0))
//						PLC_BIT_ON(M8029);
//				return;
//		}	
//}

//// ´«ÈË¼Ç£¬20170512ÐÂÔö,´ýµ÷ÊÔ
////Í£Ö¹Ê¹ÓÃÁË 
//void PLC_PLSY_STOP(u16 Y_num)
//{
//		if((Y_num == 0x0500) && (Y0_H_OE == 2))
//		{
//				Y0_H_OE=3;
//				//  TIM3_NVIC_Configuration_dis();   µ½Ê±Òª²¹ÉÏ
//				PLC_BIT_OFF(0x0500);
//				Y0_H_OE=0;
//				return;
//		}
//		else if((Y_num == 0x0501) && (Y1_H_OE == 2))
//		{
//				Y1_H_OE=3;
//				PLC_BIT_OFF(0x0501);
//		}
//		Y1_H_OE=0;
//		return;
//}



//extern u16 PWM_Y0_ON_TIMER,PWM_Y0_CYCLE,PWM_Y0_COUNT;
//extern u8 Y0_H_OE,Y1_H_OE;

//void TIM3_IRQHandler(void)
//{
//		if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
//		{
//				TIM_ClearITPendingBit(TIM3, TIM_IT_Update);  //Çå³ý¶¨Ê±Æ÷TIMx µÄÖÐ¶Ï TIM_IT ±êÖ¾Î»
//				if(Y0_H_OE==1)  //PWM
//				{
//						if(PWM_Y0_COUNT>=PWM_Y0_CYCLE)
//						{
//							 PWM_Y0_COUNT=0;
//						}
//						else
//						{
//							if(PWM_Y0_COUNT<=PWM_Y0_ON_TIMER)
//                GPIOC->ODR &=~ GPIO_Pin_3;//y0
//							else
//                GPIOC->ODR |= GPIO_Pin_3;
//							PWM_Y0_COUNT++;
//						}
//				}
//		}
//}



