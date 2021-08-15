/********************************************************/
// CPUÐèÒª£ºSTM32F103--RAMÄÚ´æ²»Ð¡ÓÚ64K	FlashÄÚ´æ²»Ð¡ÓÚ128K
// ±¾´úÂëÒÑÔÚSTM32F103RDT6¡¢VET6²âÊÔÍ¨¹ý

/********************************************************/

#include "stm32f10x.h"
#include <stdio.h>
#include <absacc.h> 
#include "PLC_IO.h"
#include "PLC_Dialogue.h"
#include "math.h"          //ÊýÑ§º¯Êý¿â 
#include <string.h>

#include "Gray.h"          //¸ñÀ×Âë×ª»»¿â
#include "plc_conf.h"

#include "modbus_host.h"
#include "bsp_uart_fifo.h"

#include "encode.h"
#include "pwm_output.h"
#include "bsp_timer.h"

const unsigned char PLC_BIT_OR[]={0X01,0X02,0X04,0X08,0X10,0X20,0X40,0X80}; // bit0~bit7
const unsigned char PLC_BIT_AND[]={0XFE,0XFD,0XFB,0XF7,0XEF,0XDF,0XBF,0X7F};



// 423ÐÂÔö

const uint8_t  HEX_ASC []={'0','1','2','3','4','5','6','7','8','9','A','B','C','D','E','F'};
const uint8_t  ASC_HEX0[]={0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f,
						               0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f,
						               0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f,
						               0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f,
						               0x00,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f};
// ÒëÂë¡¢±àÂë
const u16 DE[]={0x0000,0x0001,0x0003,0x0007,0x000F,0X001F,0X003F,0X007F,0X00FF,0X01FF,0X03FF,0X07FF,0X0FFF,0X1FFF,0X3FFF,0X7FFF,0XFFFF};	
const uint8_t  SEGD_LED[]={0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d,0x27,0x7f,0x6f,0x77,0x7c,0x39,0x5e,0x79,0x71};
							 
extern void RST_T_D_C_M_data(void);	 //ADD 20151214
extern unsigned char Y0P,Y1P;                //
extern unsigned short Plus_CMP0,Plus_CMP1;   //Âö³å±êÖ¾Î»
extern u8  X_DIY;	                           //ÂË²¨Ê±¼ä
extern u16 plc_scan_time;                     //É¨ÃèÊ±¼ä
extern void RTC_Set(u16 syear,u8 smon,u8 sday,u8 hour,u8 min,u8 sec);//Ê±¼äÐÞ¸Ä³ÌÐò
extern void PLC_IO_Refresh(void);            //IOË¢ÐÂÊä³ö³ÌÐò

extern void timer_enable(u16 timer_number);	 // ´Ë´¦ÔÚ¶¨Ê±Æ÷2ÀïÃæ£¬ÓÃÓÚ¿ªÆô¶¨Ê±Æ÷´¦Àí¹¤
extern void timer_disble(u16 timer_number);	 // ´Ë´¦ÔÚ¶¨Ê±Æ÷2ÀïÃæ     
static u8 PLC_ACC_BIT,PLC_MPS_BIT;           // ³ÌÐòÖ´ÐÐ×¨ÓÃ(ÔËËãÕ»¼°·ÖÏßÕ»)
static const u16 *PLC_Addr;                  // PLC³ÌÐòÖ¸Õë
static const u16 *PLC_Err;                   // PLC³ö´í²½
static u8 T_number,C_number;                 // T&CµØÖ·»º´æ¼Ä´æÆ÷
static u16 T_value;                          // T±È½Ï»º´æ¼Ä´æÆ÷
static u16 C_value;                          // C±È½Ï»º´æ¼Ä´æÆ÷
static u32 mov_d_addr;                       // K?M&Y&S&XÖ¸Áî»º´æ
static const u16 *PLC_P_Addr[129];	         // ·½±ãµ÷×Ó³ÌÐòÈ¡Ö¸Õë
static const u16 *p_save[129];               // µ÷×Ó³ÌÐòÊ±±£´æÉÏÒ»¸öÖ´ÐÐµãÎ»

u8  Flag_bit=0xff,Transfer_bit,Transfer_bit1;// ÆäÊµ¾ÍÊÇkµÄ±êÖ¾Î»  ¼õÐ¡º¯ÊýµÄÁ¿£¬¼õÇáCPU¸ºµ£     

u16 process[64];                             // µ÷×Ó³ÌÐòÊ±±£´æÉÏÒ»¸ö×Ó³ÌÐòÖµ
u32 trade;                                   // ×÷ÓÃÓÚ¼Ó¼õ·¨£¬¼õÐ¡º¯ÊýµÄÁ¿£¬¼õÇáCPU¸ºµ£     
u16 Transfer=0;                              // ×÷ÓÃ¶àµØ´«µÝºÍ³ÉÅú´«µÝ ¼õÐ¡º¯ÊýµÄÁ¿£¬¼õÇáCPU¸ºµ£  
u8 edit_prog;                                // ´ÓÐÂ±à³Ì»º´æ¼Ä´æÆ÷
extern u8 Write_Pro_flag;

float_union FLOAT;
s32_union   u32data,u32data1;
u64_union   u64data,u64data2;

/***************************************************FOR**************************************************/
struct 
{
	const u16 *Addr[7];  //FOR µØÖ·¼ÇÂ¼
	u16 cycle[7];        //µ±Ç°Ñ­»·µÄ´ÎÊý
	u16 count[7];        //Ä¿±êÑ­»·µÄ´ÎÊý
	u8  point;           //forÖ¸ÏòµÄµãÊý	
} FOR_CMD;

/***************************************************STL**************************************************/
static u16 PLC_STL_Addr;	    // STLÖ¸ÁîµØÖ·ºÅ
static u8  PLC_STL_Status;    // STLÖ¸Áîµ±Ç°×´Ì¬ 0ÕûÌ×³ÌÐòÃ»ÓÐSTL×´Ì¬£¬³ÌÐò1ÎªSTLÓÐ×´Ì¬£¬2ÎªSTLÍ£Ö¹×´Ì¬ 
static u8  PLC_STL_CMD;		    // STL±êÖ¾
static u8  PLC_STL_Count;     // ¼ÆÊýÏßÈ¦ÊýÁ¿
static u16 PLC_STL_Coil[256]; // ÏßÈ¦»º´æ¼Ä´æÆ÷
/********************************************************************************************************/

//317±àÐ´
struct MC_MCR
{     
//	 uint16_t MC_Addr;    // MCÖ¸ÁîµØÖ·ºÅ
	 uint16_t PLC_MC_BIT; // MCÖ¸Áîµ±Ç°×´Ì¬ 0ÕûÌ×³ÌÐòÃ»ÓÐMC×´Ì¬£¬³ÌÐò1ÎªMCÓÐ×´Ì¬£¬2ÎªMCÍ£Ö¹×´Ì¬ 
	 uint8_t  MC_Flg;     // MC±êÖ¾
	 int8_t  MC_SFR;	    // MCÀÛ¼ÓÕ»
} MC;


static u8 PLC_PL_BIT_TEST(u16 x){return((step_address[(x)/8] & PLC_BIT_OR[(x)%8])) ? (1) : (0);}
static u8 PLC_LD_BIT(u16 x){return((PLC_RAM8(RAM_ADDR+((x)/8)) & PLC_BIT_OR[(x)%8])) ? (1) : (0) ;}

static u8 PLC_LDP_TEST(void)	                        //²é¿´ÊÇ²»ÉÏÉýÑØ
{ 
	if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR)==off)//ÉÏÉýÑØÅÐ¶Ï
	{ 
		   if(PLC_ACC_BIT&0X01)			                      //µ±Ç°ÖµÅÐ¶Ï
	     {
				 PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);   //
         return 1;
	     }
			 else return 0;
	 }
	 else
	 {
			if(!(PLC_ACC_BIT&0x01))						             //µ±Ç°ÖµÅÐ¶Ï
		  PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);    //
			return 0;
	 } 
}

/*********************************************
  º¯Êý¹¦ÄÜ£ºPLC´úÂë´íÎó´¦Àí³ÌÐò
  err_id=01:Ö¸Áî³ö´í(Î´Ê¶±ðÖ¸Áî)
  err_id=02:Ö¸Áî³ö´í(ÔÝ²»Ö§³ÖÖ¸Áî)
  err_id=10:Êý¾Ý³ö´í(ÎÞ·¨Ê¶±ðÊý¾ÝÀàÐÍ)
  err_id=11:Êý¾Ý³ö´í(Êý¾Ý¶ÁÈ¡µØÖ·³¬³ö)
  err_id=12:Êý¾Ý³ö´í(±äÖ·ZµØÖ·Î´Öª)
  err_id=13:Êý¾Ý³ö´í(±äÖ·ZµØÖ·³¬³ö)
  err_id=20:CJÖ¸ÁîµØÖ·³ö´í
  D8061,M8061=PCÓ²¼þ´íÎó
  D8063,M8063=Á´½Ó,Í¨ÐÅ´íÎó
  D8064,M8064=²ÎÊý´íÎó
  D8065,M8065=Óï·¨´íÎó
  D8066,M8066=»ØÂ·´íÎó
  D8067,M8067=ÔËËã´íÎó
  D8068,M8068=ÔËËã´íÎóËø´æ
***********************************************/
void PLC_PROG_ERROR(u16 err,u16 err_id)
{
// PLC_BIT_ON(err);                              //³ö´í±êÖ¾   ÆÁ±Î
 D8012=0;	                                     //É¨ÃèÊ±¼ä
 if (D8068==0)D8067=err_id;                      //Óï·¨´íÎó
 if (D8068==0)D8068=(PLC_Err-(u16*)(0x800605D)); //±£´æ³ö´íPC²½
 D8069=D8068;
}

static void LD(u16 start_addr) // ÆðÊ¼µØÖ·£¬¼ÓÔª¼þ±àºÅÖµ
{ 
	 // ÎªSTL×´Ì¬Çø£¬È«¾Ö²½½ø
	 if( (PLC_STL_Status == 1) || (MC.MC_Flg == 1)) 
	 {  
		 if(PLC_STL_Status == 1)
		 {
				PLC_ACC_BIT<<=1;
				if(PLC_BIT_TEST(start_addr)&& PLC_BIT_TEST(PLC_STL_Addr))     
						PLC_ACC_BIT |=0x01;
		 }
#if DEBUG
#warning "7ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
		 if (MC.MC_Flg == 1) // MC,MCRÖ¸Áî
		 {
//					if(PLC_BIT_TEST(start_addr)&& PLC_BIT_TEST(MC.MC_Addr)) 
				 if(PLC_BIT_TEST(start_addr)&& (MC.PLC_MC_BIT & 0x01))     						
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);
		 }
	 }	
   else
   {  
			PLC_ACC_BIT<<=1;
			if(PLC_BIT_TEST(start_addr)) 
					PLC_ACC_BIT |=0x01;
	 }		 		
}


static void LDI(u16 start_addr)
{ 
	if( (PLC_STL_Status == 1) || (MC.MC_Flg == 1)) 
	{
			if(PLC_STL_Status == 1)                          //ÎªSTL×´Ì¬Çø  È«¾Ö²½½ø
			{   
				PLC_ACC_BIT<<=1;
				if((!(PLC_BIT_TEST(start_addr)))&&(PLC_BIT_TEST(PLC_STL_Addr)))
				PLC_ACC_BIT |=0x01;
			}
#if DEBUG
#warning "¬2019Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
		 if (MC.MC_Flg == 1) // MC,MCRÖ¸Áî
		 {
				if(PLC_BIT_TEST(start_addr)&& (MC.PLC_MC_BIT & 0x01))     		  
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
		 }
	}
	else	
	{		
		PLC_ACC_BIT<<=1;
		if(PLC_BIT_TEST(start_addr));
		else		
			PLC_ACC_BIT |=0x01;
	}
}

void AND(u16 start_addr)
{ 
	if((PLC_BIT_TEST(start_addr))&&(PLC_ACC_BIT&0X01)) 
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0XFE; 
}

static void ANI(u16 start_addr)
{ 
	if((!(PLC_BIT_TEST(start_addr)))&&(PLC_ACC_BIT&0X01)) 
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0XFE; 
}

static void OR(u16 start_addr)
{ 
	if((PLC_BIT_TEST(start_addr))||(PLC_ACC_BIT&0X01))
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0XFE; 
}

static void ORI(u16 start_addr)
{ 
	if((!(PLC_BIT_TEST(start_addr)))||(PLC_ACC_BIT&0X01)) 
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0XFE; 
}

void OUT(u16 start_addr)
{	
   if (PLC_STL_CMD == 1)                 //ÅÐ¶ÏÊÇ²»ÊÇ½øÈë²½½øÄ£Ê½
	 {
      if (PLC_STL_Status == 1)           //ÊÇ²»ÊÇ´ò¿ªSTLÄ£Ê½
			{
				 if(start_addr < 0X000A)//ÅÐ¶Ï¿ªÊ¼²½½ø S000-S009
			   {
             if((PLC_ACC_BIT&0x01)==0x01)
             {	
							   PLC_BIT_OFF(PLC_STL_Addr); //OFF			      
							   PLC_BIT_ON(start_addr);    //ON						 
				     }
			   }
				 else 
				 {
					   if(PLC_BIT_TEST(PLC_STL_Addr))
					   {						 
				        if((PLC_ACC_BIT&0x01)==0x01)             
								{ 
									PLC_BIT_ON(start_addr); //ON
								  PLC_STL_Coil[PLC_STL_Count++]=start_addr;//¼ÇÂ¼²½½øÖÐONÏßÈ¦µØÖ· Î»ÏÂ¸ö²½½ø³ÉÁ¢Çå³ýÓÃ
								}       
				        else 
 								  PLC_BIT_OFF(start_addr); //OFF 
						 }

				 }
     }
     else
		 {
				 if(start_addr < 0X000A)//ÅÐ¶Ï¿ªÊ¼²½½ø S000-S009
			   {
				     if(PLC_ACC_BIT & 0x01)
				     {
				       PLC_BIT_ON(start_addr); //ON
				     }
				 }
				 else
				 {
				    if(PLC_ACC_BIT&0x01)
				       PLC_BIT_ON(start_addr); //ON 
						else 
						   PLC_BIT_OFF(start_addr); //OFF 
				 }
     }
	 }
	 else
	 {
       if(PLC_ACC_BIT&0X01)
					PLC_BIT_ON(start_addr); //ON
	     else
					PLC_BIT_OFF(start_addr); //OFF 
   }
}


static void BIT_SET(u16 start_addr)//Î»ÉèÖÃ
{ 
	u8 temp;
	if(PLC_ACC_BIT&0x01)
	{
		if (PLC_STL_Status == 1) // ÎªSTL×´Ì¬Çø
		{
			for(temp=0;temp<=PLC_STL_Count;temp++)
				PLC_BIT_OFF(PLC_STL_Coil[temp]); //Çå³ýÉÏ´ÎONÏßÈ¦×´Ì¬
			
			PLC_BIT_OFF(PLC_STL_Addr); // OFF
			PLC_BIT_ON(start_addr); // ON
			PLC_STL_Count=0; // Çå³ýÉÏ´Î¼ÇÂ¼ONÏßÈ¦ÊýÁ¿
		}
		else
    {			
			PLC_BIT_ON(start_addr); // 0N
		}
	}
}


static void RST(u16 start_addr)//¸´Î»Î»
{ 
  if((PLC_ACC_BIT&0X01)==0X01)
  PLC_BIT_OFF(start_addr);     //OFF 
}

static void RET(void)
{  
  PLC_STL_Status =0;               //ÍË³ö²½½øÄ£Ê½ ÈÃ³ÌÐò½øÈëÌÝÐÎÍ¼
}

void STL(u16 start_addr)	      //²½½ø Ä£Ê½
{
	PLC_STL_CMD = 1;            //È«¾Ö³ÌÐòÆôÓÃ²½½ø±êÖ¾
	PLC_STL_Status = 1;         //Æô¶¯²½½øÄ£Ê½
	PLC_STL_Addr = start_addr;  //¼ÇÂ¼²½½øµØÖ·
	PLC_ACC_BIT<<=1;
	if(PLC_BIT_TEST(PLC_STL_Addr))     
			PLC_ACC_BIT |=0x01;
}

// ´«ÈË¼Ç£¬20160926ÓÅ»¯
static void other_function(u8 process_addr)
{
	 switch(process_addr)
   { 
		case 0xF8: //¿é´®Áª ANB 
    {			
			PLC_ACC_BIT = (PLC_ACC_BIT >> 1)   & ((PLC_ACC_BIT & 0x01)|0xFE);           
			break;  
		}
		case 0xF9: //¿é²¢Áª ORB
    {			
			PLC_ACC_BIT = (PLC_ACC_BIT >> 1)   | (PLC_ACC_BIT & 0x01);                  
			break;  
	  }
		case 0xFA: //½øÕ»   MPS
    {			
			PLC_MPS_BIT = (PLC_MPS_BIT << 1)   | (PLC_ACC_BIT & 0x01);                  
			break;  
		}
		case 0xFB: //¶ÁÕ»   MRD
    {			
			PLC_ACC_BIT = (PLC_ACC_BIT & 0xfe) | (PLC_MPS_BIT & 0x01);                  
			break;	
		}
		case 0xFC: //³öÕ»   MPP
    {			
			PLC_ACC_BIT = (PLC_ACC_BIT & 0xfe) | (PLC_MPS_BIT & 0x01),PLC_MPS_BIT >>= 1;
			break;  
		}
		case 0xFD: // È¡·´   INV  
		{
			PLC_ACC_BIT = (PLC_ACC_BIT & 0xfe) | (~PLC_ACC_BIT & 0x01);                 
			break;
		}
		case 0xFF: //È¡·´   POP  
    {			
			break;  
		}
		default:
		{
			PLC_PROG_ERROR(M8064,02);                                                        
		  break;
		}
   }
}


static void LPS(void)              //M1536~M3071Î»LPSÖ¸Áîº¯Êý
{ 
	 if(PLC_ACC_BIT&0x01)
	 {
		  if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR)==0)
		  {
			   PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);
			   PLC_BIT_ON((0x2fff&*PLC_Addr));	 
		  }
			else{PLC_BIT_OFF((0x2fff&*PLC_Addr));}
	 }
	 else{PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);}
	 PLC_Addr++;
}

static void LPF(void)              //M1536~M3071Î»LPSÖ¸Áîº¯Êý
{ 
   if(PLC_ACC_BIT&0x01)
	 {
		if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR)==0)
		{PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);}
	 }
	 else
	 {
		   if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR)) 
		   {
			   PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);	 
		       PLC_BIT_ON((0x2fff&*PLC_Addr));
		   }	 
		   else{PLC_BIT_OFF((0x2fff&*PLC_Addr));} 
	 }
	 PLC_Addr++;
}

// 8×¢£ºÓÐ¿ÉÄÜÓÐÎÊÌâ£¿£¿£¿
static void RESET_T(u8 process_addr) //¶¨Ê±Æ÷¸´Î»
{  
	if(PLC_ACC_BIT&0x01)//µ±Ç°ÖµÊÇ·ñÓÐÐ§
	{
		PLC_BIT_OFF(0x600 + process_addr);//Òç³öÏßÈ¦
		
		PLC_BIT_OFF(0x2600 + process_addr);//Ê¹ÄÜÏßÈ¦ 0x1600£¿
		PLC_BIT_ON(0x2300 + process_addr); //¸´Î»ÏßÈ¦ 0x3800£¿
		
		plc_16BitBuf[0x0800 + process_addr]=0;//Êµ¼Ê¼ÆÊý¼´µ±Ç°Öµ
	}
	else
	{
	  PLC_BIT_OFF(0x2300 + process_addr);//¸´Î»ÏßÈ¦ 0x3800£¿
	}
}

// 0423
static void RESET_C(u8 process_addr) //¶¨Ê±Æ÷¸´Î»
{ 
	static u16 *p_data;
	if((PLC_ACC_BIT&0x01)==0x01) //µ±Ç°ÖµÊÇ·ñÓÐÐ§
	{ 
		if((process_addr >= 200) && (process_addr <= 255))
		{
			/* 3ÐÂÔö£¬±àÂëÆ÷ */
#if ENCODE_FUNC ==1			
			if(C_number == 236)
			{
					if(S_Cap_Pulse_Pro[0].used==1)
					{
							Encoder_A0_Restore();
						  C236 =0;	
							S_Cap_Pulse_Pro[0].used=0;
					}
			}
		  else if(C_number == 239)
			{								
				 if(S_Cap_Pulse_Pro[1].used==1)
				 {
						Encoder_A1_Restore();
					  C239 =0;	
						S_Cap_Pulse_Pro[1].used=0;
				 }
			}
		  else if(C_number == 251)
			{
				 if(S_Cap_Pulse_Pro[0].used==1)
				 {
						 Encoder_AB0_Restore();
						 S_Cap_Pulse_Pro[0].used=0;
				 }
			}
			else if(C_number == 253)
			{
					if(S_Cap_Pulse_Pro[1].used==1)
					{
						 Encoder_AB1_Restore();
						 S_Cap_Pulse_Pro[1].used=0;
					}
			}
//			else
#endif /* #if ENCODE_FUNC ==1	*/
//			{
				p_data =plc_16BitBuf + 0x0500 + process_addr; //Ö¸ÏòÖµµØÖ·
				*p_data =0; //ÇåÁãµØÖ· ¸ßÎ»
				p_data +=1; //ÒòÎªÊÇ32Î»
				*p_data =0; //ÇåÁãµØÖ· µÍÎ»
				PLC_BIT_OFF( 0x00E0 + process_addr); //Ö¸ÏòÒç³öÏßÈ¦²¢ÇåÒç³öÏßÈ¦ 
//			}
		}
		else
		{
				p_data=plc_16BitBuf + 0x0500+process_addr; //Ö¸ÏòÖµµØÖ·
				*p_data=0; //ÇåÁãµØÖ·
				PLC_BIT_OFF(0x00E0+process_addr); //Ö¸ÏòÒç³öÏßÈ¦²¢ÇåÒç³öÏßÈ¦               
		}
	}
	OUT(0X3700+process_addr);
}

static void RST_T_C(void)                            //ËùÓÐT_CÎ»RSTÖ¸Áîº¯Êý
{  
	switch(*PLC_Addr/0x100)
	{
		case 0x86: RESET_T(*PLC_Addr),PLC_Addr++;break;//¸´Î»T
		case 0x8E: RESET_C(*PLC_Addr),PLC_Addr++;break;//¸´Î»C
	}
}

 
static void MOV_TO_K_H(u8 i,u32 data,u8 addr)//½øÐÐ MOV ?? K?X&Y&S&M µØÖ·¼ÆËã
{  
	u8 LL_BIT;                                 //ÐèÒªÏò×óÒÆ¶¯¶àÉÙÎ»ÓÃ¼Ä´æÆ÷
	u16 JOB_ADDR;
	int64_t MOV_DATA_64BIT,MOV_DATA_64BIT_BACKUP,MOV_DATA_BACKUP1;  //ÒÆ¶¯32Î»Êý¾Ý
	mov_d_addr |=addr<<8; 
	mov_d_addr +=Transfer;                      //³ÉÅú´«µÝºÍ¶àµãÊ± Transfer»áÓÐÊý¾ÝÆ½Ê±¶¼ÊÇ0
	LL_BIT =mov_d_addr%0x20;						        //ÐèÒªÒÆ¶¯¶àÉÙÎ»
	JOB_ADDR =(mov_d_addr/0x20)*4;              //ËùÔÚµÄÆðÊ¼µØÖ·  
	
	switch(i)							 
	{ //ÒÆ¶¯Î»Êý,ÐèÒªµÄÊý¾Ý×öºÃ´¦Àí,½«Êý¾ÝÒÆ¶¯ÐèÒªµÄÎ»Êý,ºóÃæÒª½«Êý¾ÝÈ¡·´ÓÃ
		case 0x82: // ´«ËÍK1¼´4Î»
		{
			MOV_DATA_64BIT_BACKUP =data&0X0000000F;
		  MOV_DATA_64BIT_BACKUP <<=LL_BIT;
		  MOV_DATA_BACKUP1 =~(0X0000000F<<LL_BIT);
   		break;
		}
		case 0x84: // ´«ËÍK2¼´8Î»
		{
			MOV_DATA_64BIT_BACKUP =data&0X000000FF;
		  MOV_DATA_64BIT_BACKUP <<=LL_BIT;
		  MOV_DATA_BACKUP1 =~(0X000000FF<<LL_BIT); 
		  break;
		}
		case 0x86: // ´«ËÍK3¼´12Î»
		{
			MOV_DATA_64BIT_BACKUP=data&0X00000FFF;
		  MOV_DATA_64BIT_BACKUP<<=LL_BIT;
		  MOV_DATA_BACKUP1=~(0X00000FFF<<LL_BIT); 
		  break;
		}
		case 0x88: // ´«ËÍK4¼´16Î»
		{
			MOV_DATA_64BIT_BACKUP =data&0X0000FFFF;
			MOV_DATA_64BIT_BACKUP <<=LL_BIT;
			MOV_DATA_BACKUP1 =~(0X0000FFFF<<LL_BIT); 
			break;
		}
		case 0x8A: //´«ËÍK5¼´20Î»
		{
			MOV_DATA_64BIT_BACKUP=data&0X000FFFFF;
		  MOV_DATA_64BIT_BACKUP<<=LL_BIT;
		  MOV_DATA_BACKUP1=~(0X000FFFFF<<LL_BIT); 
		  break;
		}
		case 0x8C: //´«ËÍK6¼´24Î»
		{
			MOV_DATA_64BIT_BACKUP=data&0X00FFFFFF;
		  MOV_DATA_64BIT_BACKUP<<=LL_BIT;
		  MOV_DATA_BACKUP1=~(0X00FFFFFF<<LL_BIT); 
		  break;
		}
		case 0x8E: //´«ËÍK7¼´28Î»
		{
			MOV_DATA_64BIT_BACKUP=data&0X0FFFFFFF;
		  MOV_DATA_64BIT_BACKUP<<=LL_BIT;
		  MOV_DATA_BACKUP1=~(0X0FFFFFFF<<LL_BIT); 
		  break;
		}
		case 0x90: //´«ËÍK8¼´32Î»
		{
			MOV_DATA_64BIT_BACKUP=data&0XFFFFFFFF;
		  MOV_DATA_64BIT_BACKUP<<=LL_BIT;
		  MOV_DATA_BACKUP1=~(0XFFFFFFFF<<LL_BIT); 
		  break;
		}
		default: 
    {			
			PLC_Addr+=3; 
		  break;  //Óöµ½²»Ö§³ÖµÄÃüÁî
		}
	}                                          
	MOV_DATA_64BIT=PLC_RAM64(RAM_ADDR+JOB_ADDR);
	MOV_DATA_64BIT&=MOV_DATA_BACKUP1;             //½«ÐèÒª´«ËÍµÄÎ»ÖÃÇå¿Õ 
	MOV_DATA_64BIT|=MOV_DATA_64BIT_BACKUP;        //´«ÈëÐèÒªµ½µÄÎ»ÖÃ   
	PLC_RAM64(RAM_ADDR+JOB_ADDR)=MOV_DATA_64BIT;  //½«Êý¾Ý´«µ½Ä¿±êÎ»ÖÃ
}
 

static signed int MOV_K(u8 Addr)	              //½øÐÐK?X&Y&S&M¼ÆËã
{ 
	static u16 LL_BIT,JOB_ADDR;                   //ÐèÒªÏò×óÒÆ¶¯¶àÉÙÎ»ÓÃ¼Ä´æÆ÷
	static uint64_t MOV_DATA_64BIT;               //ÒÆ¶¯64Î»Êý¾Ý
	mov_d_addr|=(Addr<<8);                    
	mov_d_addr+=Transfer;                         //³ÉÅú´«µÝºÍ¶àµãÊ± Transfer»áÓÐÊý¾ÝÆ½Ê±¶¼ÊÇ0
	LL_BIT=mov_d_addr%0x20;						            //ÐèÒªÒÆ¶¯¶àÉÙÎ»
	JOB_ADDR=(mov_d_addr/0x20)*4;                 //ËùÔÚµÄÆðÊ¼µØÖ·                 
	MOV_DATA_64BIT=PLC_RAM64(RAM_ADDR+JOB_ADDR),
	MOV_DATA_64BIT>>=LL_BIT; 									 
	return  (signed int)MOV_DATA_64BIT;
}

//¼ÆËã³ö¸ßÎ»µØÖ·
u16 D_C_T_addr(u8 l_value)
{ 
	static u16 temp; 
	switch(*PLC_Addr/0x100)
	{
		case 0x80: //´óÓÚµÈÓÚD1000
		{
			temp=l_value+((*PLC_Addr%0x100)*0x100),temp=0x0700+temp/2,PLC_Addr++;      
		  break;
		}
		case 0x82: //Ëã³öTµÄµØÖ·£¬½«µØÖ·±äÎªÖµ
		{
			temp=l_value+((*PLC_Addr%0x100)*0x100),temp=0x0800+temp/2,PLC_Addr++;      
		  break;
		}
		case 0x84: //Ëã³öCµÄµØÖ·£¬½«µØÖ·±äÎªÖµ
		{
			temp=l_value+((*PLC_Addr%0x100)*0x100),temp=0x0500+temp/2,PLC_Addr++;      
		  break;
		}
		case 0x86: //Ëã³öDµÄµØÖ·£¬½«µØÖ·±äÎªÖµ
		{
			temp=l_value+((*PLC_Addr%0x100)*0x100),temp=0x1000+temp/2,PLC_Addr++;      
		  break;
		}
		case 0x88: //´óÓÚµÈÓÚD1000
		{
			temp=l_value+((*PLC_Addr%0x100)*0x100),temp=0x1000+temp/2+1000,PLC_Addr++; 
		  break;
		}
	}
	return temp;
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static u16 addr_value(void)
// ¹¦ÄÜÃèÊö£º ¼ÆËãPLCµØÖ·»òkµÄÊµÊý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  µØÖ·»òÊý¾Ý     
// È«¾Ö±äÁ¿:  

//-------------------------------------------------------------------------------------------------------
// ÐÞ¸ÄÈË:
// ÈÕ¡¡ÆÚ:
// ±¸  ×¢: ÓÅ»¯³ÌÐòÊýÁ¿²âÊÔÖÐ²¿·ÖÖ¸Áî²âÊÔ  ÓÅ»¯ºó·µ»ØµØÖ· kÊÇÊý¾Ý
//-------------------------------------------------------------------------------------------------------
//=======================================================================================================
static u16 addr_value(void)                                        
{  
	static u8 temp;static u16 temp1;
	switch(*PLC_Addr/0x100)
	{
		case 0x84: 
		{
				temp=*PLC_Addr;
				PLC_Addr++;
				temp1=*PLC_Addr<<8|temp;
				PLC_Addr++;
				Flag_bit=0;
				break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ
		}			
		case 0x86: 
		{
				temp=*PLC_Addr;
				PLC_Addr++;
				temp1=D_C_T_addr(temp);                       
				break;//Ëã³öD¡¢C¡¢TµÄµØÖ·   
    }			
	}
	return temp1;
}



//=======================================================================================================
// º¯ÊýÃû³Æ:  static u32 addr_value_prog(void)   
// ¹¦ÄÜÃèÊö£º ¼ÆËãPLCµØÖ·»òkµÄÊµÊý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  µØÖ·»òÊý¾Ý     
// È«¾Ö±äÁ¿:  

//-------------------------------------------------------------------------------------------------------
// ÐÞ¸ÄÈË:
// ÈÕ¡¡ÆÚ:
// ±¸  ×¢: 
//=======================================================================================================
static u32 addr_value_prog(void)                                      
{  
	static u32 temp; 
	u16 Type_F,temp2,Data1,Data2;
	Data1=*PLC_Addr;PLC_Addr++;Data2=*PLC_Addr;
	temp2=Type_F=0;
	Type_F   = (Data1 & 0xff00);
	Type_F  |= (Data2 >> 8);
	
	temp2  = (Data2 << 8);
	temp2 |=mov_d_addr=(u8)Data1;
	
	if(Type_F == 0x8680)      temp=RAM_D8000_ADDR+temp2,                  PLC_Addr++;//Ëã³öDµÄµØÖ· D8000
	else if(Type_F == 0x8682) temp=RAM_T_ADDR+temp2,                      PLC_Addr++;//Ëã³öTµÄµØÖ· 
	else if(Type_F == 0x8684) temp=RAM_C_ADDR+temp2,                      PLC_Addr++;//Ëã³öCµÄµØÖ·
	else if(Type_F == 0x8686) temp=RAM_D_ADDR+temp2,                      PLC_Addr++;//Ëã³öDµÄµØÖ· 
	else if(Type_F == 0x8688) temp=RAM_D1000_ADDR+temp2,                  PLC_Addr++;//´óÓÚµÈÓÚD1000
	else if(Type_F == 0x8482) temp=MOV_K(*PLC_Addr)&0X0000000F,Flag_bit=0,PLC_Addr++;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
	else if(Type_F == 0x8484) temp=MOV_K(*PLC_Addr)&0X000000FF,Flag_bit=0,PLC_Addr++;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
	else if(Type_F == 0x8486) temp=MOV_K(*PLC_Addr)&0X00000FFF,Flag_bit=0,PLC_Addr++;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
	else if(Type_F == 0x8488) temp=MOV_K(*PLC_Addr)&0X0000FFFF,Flag_bit=0,PLC_Addr++;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
	else if(Type_F == 0x848A) temp=MOV_K(*PLC_Addr)&0X000FFFFF,Flag_bit=0,PLC_Addr++;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
	else if(Type_F == 0x848C) temp=MOV_K(*PLC_Addr)&0X00FFFFFF,Flag_bit=0,PLC_Addr++;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
	else if(Type_F == 0x848E) temp=MOV_K(*PLC_Addr)&0X0FFFFFFF,Flag_bit=0,PLC_Addr++;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
	else if(Type_F == 0x8490) temp=MOV_K(*PLC_Addr),           Flag_bit=0,PLC_Addr++;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ  
	return temp;
}

unsigned short V0_V3(u16 temp1)
{
	u8 temp=PLC_v_z_addr(temp1);
	if(temp==0)       return D8029;
	else if(temp==1)  return D8183;
	else if(temp==2)  return D8185;
	else if(temp==3)  return D8187;
	else	return 0;
}

unsigned short V4_V7(u16 temp1)
{
	u8 temp=PLC_v_z_addr(temp1);
	if(temp==0)       return D8189;
  else if(temp==1)  return D8191;
  else if(temp==2)  return D8193;
  else if(temp==3)  return D8195;
  else	return 0;
}

unsigned short Z0_Z3(u16 temp1)
{
	u8 temp=PLC_v_z_addr(temp1);
	if(temp==0)       return D8028;
  else if(temp==1)  return D8182;
  else if(temp==2)  return D8184;
  else if(temp==3)  return D8186;
  else	return 0;
}

unsigned short Z4_Z7(u16 temp1)
{
	u8 temp=PLC_v_z_addr(temp1);
	if(temp==0)       return D8188;
  else if(temp==1)  return D8190;
  else if(temp==2)  return D8192;
  else if(temp==3)  return D8194;
  else	return 0;
}

unsigned int DZ0_Z3(u16 temp1)
{
	u8 temp=PLC_v_z_addr(temp1);
	if(temp==0)       return D8028+D8029*0X10000;
  else if(temp==1)  return D8182+D8183*0X10000;
  else if(temp==2)  return D8184+D8184*0X10000;
  else if(temp==3)  return D8186+D8185*0X10000;
  else	return 0;
}

unsigned short DZ4_Z7(u16 temp1)
{
	u8 temp=PLC_v_z_addr(temp1);
	if(temp==0)       return D8188+D8189*0X10000;
  else if(temp==1)  return D8190+D8191*0X10000;
  else if(temp==2)  return D8192+D8193*0X10000;
  else if(temp==3)  return D8194+D8193*0X10000;
  else	return 0;
}
//=======================================================================================================
// º¯ÊýÃû³Æ:  static void target(void)
// ¹¦ÄÜÃèÊö£º ¼Ó¼õ·¨¡°Óë¡±¡°»ò¡±¡°Òì»ò¡±¹²ÓÃ¸³Öµº¯Êý	ÈçDMOV¡¢DADD¡¢DSUBµÈÖ¸ÁîµÄ½á¹û´«µÝ³öÈ¥
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void D_target(void)                                      
{  
	 u16 Type_F,temp2,Data1,Data2;
	 Data1=*PLC_Addr;PLC_Addr++;Data2=*PLC_Addr;
	 temp2=Type_F=0;
	 Type_F   = (Data1 & 0xff00);
	 Type_F  |= (Data2 >> 8);
/************************************/	
	 temp2  = (Data2 << 8);
	 temp2 |=mov_d_addr=(u8)Data1;
/************************************/	
	switch(Type_F)
	{
	  case 0x8480: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ  
		case 0x8482: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case 0x8484: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case 0x8486: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case 0x8488: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case 0x848A: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case 0x848C: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case 0x848E: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case 0x8490: MOV_TO_K_H(Type_F,trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ     
		
		case 0x8680: PLC_RAM32(RAM_D8000_ADDR+temp2+Transfer)=trade,PLC_Addr++;break; //Ëã³öDµÄµØÖ· D8000
		case 0x8682: PLC_RAM32(RAM_T_ADDR+temp2+Transfer)=trade,PLC_Addr++;break; //Ëã³öTµÄµØÖ· 
		case 0x8684: PLC_RAM32(RAM_C_ADDR+temp2+Transfer)=trade,PLC_Addr++;break; //Ëã³öCµÄµØÖ·
		case 0x8686: PLC_RAM32(RAM_D_ADDR+temp2+Transfer)=trade,PLC_Addr++;break; //Ëã³öDµÄµØÖ· 
		case 0x8688: PLC_RAM32(RAM_D1000_ADDR+temp2+Transfer)=trade,PLC_Addr++;break; //´óÓÚµÈÓÚD1000
		/************************************************K1M0¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA482: mov_d_addr=+DZ0_Z3(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K1M0µÄV0-V3	
		case 0xA483: mov_d_addr=+DZ4_Z7(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K2M0¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA484: mov_d_addr=+DZ0_Z3(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K2M0µÄV0-V3	
		case 0xA485: mov_d_addr=+DZ4_Z7(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K3M0¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA486: mov_d_addr=+DZ0_Z3(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K3M0µÄV0-V3	
		case 0xA487: mov_d_addr=+DZ4_Z7(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K4M0¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA488: mov_d_addr=+DZ0_Z3(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K4M0µÄV0-V3
		case 0xA489: mov_d_addr=+DZ4_Z7(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K4M0µÄV4-V7		
		/************************************************K5M0¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA48A: mov_d_addr=+DZ0_Z3(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K5M0µÄV0-V3	
		case 0xA48B: mov_d_addr=+DZ4_Z7(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K5M0µÄV4-V7		
		/************************************************K6M0¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA48C: mov_d_addr=+DZ0_Z3(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K6M0µÄV0-V3	
		case 0xA48D: mov_d_addr=+DZ4_Z7(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K6M0µÄV4-V7		
		/************************************************K7M0¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA48E: mov_d_addr=+DZ0_Z3(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K7M0µÄV0-V3	
		case 0xA48F: mov_d_addr=+DZ4_Z7(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K7M0µÄV4-V7		
		/************************************************K8M0¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA490: mov_d_addr=+DZ0_Z3(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//k8M0µÄV0-V4	
		case 0xA491: mov_d_addr=+DZ4_Z7(temp2),MOV_TO_K_H(Type_F,trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K8M0µÄV4-V7			
		/************************************************T¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA682: PLC_RAM32(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+DZ0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄZ0-Z3
		case 0xA683: PLC_RAM32(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+DZ4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄZ4-Z7
		/************************************************C¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA684: 
			PLC_RAM32(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+DZ0_Z3(temp2)*2)=(u16)trade;
		  PLC_Addr++;
		  break;//Ëã³öCµÄµØÖ·£¬µÄZ0-Z3
		case 0xA685: PLC_RAM32(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+DZ4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ4-Z7
		/************************************************D¼Ä´æÆ÷"Z"*******************************************************************/
		case 0xA686: PLC_RAM32(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+DZ0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ0-Z3
		case 0xA687: PLC_RAM32(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+DZ4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ4-Z7
		case 0xA688: PLC_RAM32(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+DZ0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ0-Z3
		case 0xA689: PLC_RAM32(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+DZ4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ4-Z7
 }
	 PLC_Addr+=2;
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void target(void)
// ¹¦ÄÜÃèÊö£º ¼Ó¼õ·¨¡°Óë¡±¡°»ò¡±¡°Òì»ò¡±¹²ÓÃ¸³Öµº¯Êý	ÈçMOV¡¢ADD¡¢SUBµÈÖ¸ÁîµÄ½á¹û´«µÝ³öÈ¥
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void target(void)                                      
{  
	 u16 Type_F,temp2,Data1,Data2;
	 Data1 =*PLC_Addr;
	 PLC_Addr++;
	 Data2 =*PLC_Addr;
	
	 temp2=Type_F=0;
	 Type_F  = (Data1 & 0xff00);
	 Type_F  |= (Data2 >> 8);
/************************************/	
	 temp2  = (Data2 << 8);
	 temp2 |=mov_d_addr=(u8)Data1;
/************************************/	
	switch(Type_F)
	{
		/* ½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ */
		case  0x8482:
		case  0x8484:
		case  0x8486:
		case  0x8488:
		{
			MOV_TO_K_H(Type_F,(u16)trade,*PLC_Addr);
		  PLC_Addr++;
		  Transfer_bit=1;
		  break;
    }			
//    case  0x8482: MOV_TO_K_H(Type_F,(u16)trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    		
//		case  0x8484: MOV_TO_K_H(Type_F,(u16)trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
//		case  0x8486: MOV_TO_K_H(Type_F,(u16)trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
//		case  0x8488: MOV_TO_K_H(Type_F,(u16)trade,*PLC_Addr),PLC_Addr++,Transfer_bit=1;break; //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		
		case  0x8680: PLC_RAM16(RAM_D8000_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //Ëã³öDµÄµØÖ· D8000
		case  0x8682: PLC_RAM16(RAM_T_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //Ëã³öTµÄµØÖ· 
		case  0x8684: PLC_RAM16(RAM_C_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //Ëã³öCµÄµØÖ·
		case  0x8686: //Ëã³öDµÄµØÖ· 
		{
			PLC_RAM16(RAM_D_ADDR+temp2+Transfer)=(u16)trade;
			PLC_Addr++;
			break; 
		}
		case  0x8688: PLC_RAM16(RAM_D1000_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //´óÓÚµÈÓÚD1000
		/************************************************K1M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9482: mov_d_addr=+V0_V3(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K1M0µÄV0-V3	
		case  0x9483: mov_d_addr=+V4_V7(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K2M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9484: mov_d_addr=+V0_V3(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K2M0µÄV0-V3	
		case  0x9485: mov_d_addr=+V4_V7(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K3M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9486: mov_d_addr=+V0_V3(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K3M0µÄV0-V3	
		case  0x9487: mov_d_addr=+V4_V7(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K4M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9488: mov_d_addr=+V0_V3(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K4M0µÄV0-V3	
		case  0x9489: mov_d_addr=+V4_V7(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K4M0µÄV4-V7						
		/************************************************T¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9682: PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄV0-V3
		case  0x9683: PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄV4-V7
		/************************************************C¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9684: PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄV0-V3
		case  0x9685: PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄV4-V7
		/************************************************D¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9686: PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄV0-V3
		case  0x9687: PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄV4-V7
		case  0x9688: PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄV0-V3
		case  0x9689: PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄV4-V7
		
		/************************************************K1M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA482: mov_d_addr=+Z0_Z3(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K1M0µÄV0-V3	
		case  0xA483: mov_d_addr=+Z4_Z7(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K2M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA484: mov_d_addr=+Z0_Z3(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K2M0µÄV0-V3	
		case  0xA485: mov_d_addr=+Z4_Z7(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K3M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA486: mov_d_addr=+Z0_Z3(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K3M0µÄV0-V3	
		case  0xA487: mov_d_addr=+Z4_Z7(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K4M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA488: mov_d_addr=+Z0_Z3(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K4M0µÄV0-V3
		case  0xA489: mov_d_addr=+Z4_Z7(temp2),MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K4M0µÄV4-V7			
		/************************************************T¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA682: PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ0-Z3
		case  0xA683: PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ4-Z7
		/************************************************C¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA684: PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ0-Z3
		case  0xA685: PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ4-Z7
		/************************************************D¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA686: PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ0-Z3
		case  0xA687: PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ4-Z7
		case  0xA688: PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ0-Z3
		case  0xA689: PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ4-Z7
    }
}

static s16 Special_cos_value(u16 num)                                      
{  
  static s16 temp; 
	 u16 Type_F,temp2,Data1,Data2;
	
	 Data1=*PLC_Addr;
	 PLC_Addr++;
	 Data2=*PLC_Addr;
	
	 temp2=Type_F=0;
	 Type_F = (Data1 & 0xff00)|(Data2 >> 8);
/************************************/	
	 temp2  = (Data2 << 8);
	 temp2 |=mov_d_addr=(u8)Data1;
/************************************/	
	
	// Type_F = 0x8480Ê±×öÈçÏÂ´¦Àí
	if((Type_F == 0x8480) || (Type_F == 0x9480) || (Type_F == 0xA480))
		Type_F |= (num <<1);	
	
	switch(Type_F)
	{
		case  0x8080: //Ëã³öKÖµ
		{
			temp=temp2;                                    
			PLC_Addr++;
			break;  
		}
		case  0x8280: //Ëã³öHÖµ
		{
			temp=temp2,                                      
			PLC_Addr++;
			break; 
		}
		case  0x8482: temp=MOV_K(*PLC_Addr)&0X0000000F,Transfer_bit1=1,PLC_Addr++;break;  //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8484: temp=MOV_K(*PLC_Addr)&0X000000FF,Transfer_bit1=1,PLC_Addr++;break;  //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8486: temp=MOV_K(*PLC_Addr)&0X00000FFF,Transfer_bit1=1,PLC_Addr++;break;  //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8488: temp=MOV_K(*PLC_Addr)&0X0000FFFF,Transfer_bit1=1,PLC_Addr++;break;  //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    	
		case  0x8680: //Ëã³öDµÄµØÖ· D8000
		{
			temp=PLC_RAM16(RAM_D8000_ADDR + temp2 + Transfer);
			PLC_Addr++;
			break;         
		}
		case  0x8682: //Ëã³öTµÄµØÖ·
		{
			temp=PLC_RAM16(RAM_T_ADDR + temp2 + Transfer);
			PLC_Addr++;
			break;         
		}			
		case  0x8684: //Ëã³öCµÄµØÖ·
		{
			temp=PLC_RAM16(RAM_C_ADDR + temp2 + Transfer);
			PLC_Addr++;
			break;         
		}
		case  0x8686: //Ëã³öDµÄµØÖ· 
		{
			temp=PLC_RAM16(RAM_D_ADDR + temp2 + Transfer);
			PLC_Addr++; 
			break;         
		}
		case  0x8688: //´óÓÚµÈÓÚD1000
		{
			temp=PLC_RAM16(RAM_D1000_ADDR + temp2 + Transfer);
			PLC_Addr++;
			break;         
		}
		/************************************************K¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9080: temp=temp2+D8029,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV0
		case  0x9081: temp=temp2+D8183,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV1
		case  0x9082: temp=temp2+D8185,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV2
		case  0x9083: temp=temp2+D8187,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV3
		case  0x9084: temp=temp2+D8189,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV4
		case  0x9085: temp=temp2+D8191,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV5
		case  0x9086: temp=temp2+D8193,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV6
		case  0x9087: temp=temp2+D8195,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV7
		case  0x9280: temp=temp2+D8029,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV0
		case  0x9281: temp=temp2+D8183,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV1
		case  0x9282: temp=temp2+D8185,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV2
		case  0x9283: temp=temp2+D8187,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV3
		case  0x9284: temp=temp2+D8189,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV4
		case  0x9285: temp=temp2+D8191,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV5
		case  0x9286: temp=temp2+D8193,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV6
		case  0x9287: temp=temp2+D8195,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV7 	
		
		/************************************************K1M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9482: mov_d_addr=+V0_V3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV0-V3	
		case  0x9483: mov_d_addr=+V4_V7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K2M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9484: mov_d_addr=+V0_V3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV0-V3	
		case  0x9485: mov_d_addr=+V4_V7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K3M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9486: mov_d_addr=+V0_V3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV0-V3	
		case  0x9487: mov_d_addr=+V4_V7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K4M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9488: mov_d_addr=+V0_V3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV0-V3	
		case  0x9489: mov_d_addr=+V4_V7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV4-V7	


		/************************************************T¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9682: temp=PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2),PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄV0-V3
		case  0x9683: temp=PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2),PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄV4-V7
		/************************************************C¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9684: temp=PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2),PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄV0-V3
		case  0x9685: temp=PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2),PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄV4-V7
		/************************************************D¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9686: temp=PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2),PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄV0-V3
		case  0x9687: temp=PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2),PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄV4-V7
		case  0x9688: temp=PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2),PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄV0-V3
		case  0x9689: temp=PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2),PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄV4-V7
	
		case  0xA080: temp=temp2+D8028,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ0
		case  0xA081: temp=temp2+D8182,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ1
		case  0xA082: temp=temp2+D8184,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ2
		case  0xA083: temp=temp2+D8186,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ3
		case  0xA084: temp=temp2+D8188,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ4
		case  0xA085: temp=temp2+D8190,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ5
		case  0xA086: temp=temp2+D8192,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ6
		case  0xA087: temp=temp2+D8194,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ7 	
		case  0xA280: temp=temp2+D8028,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ0
		case  0xA281: temp=temp2+D8182,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ1
		case  0xA282: temp=temp2+D8184,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ2
		case  0xA283: temp=temp2+D8186,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ3
		case  0xA284: temp=temp2+D8188,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ4
		case  0xA285: temp=temp2+D8190,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ5
		case  0xA286: temp=temp2+D8192,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ6
		case  0xA287: temp=temp2+D8194,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ7 	
		/************************************************K1M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA482: mov_d_addr=+Z0_Z3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV0-V3	
		case  0xA483: mov_d_addr=+Z4_Z7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K2M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA484: mov_d_addr=+Z0_Z3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV0-V3	
		case  0xA485: mov_d_addr=+Z4_Z7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K3M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA486: mov_d_addr=+Z0_Z3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV0-V3	
		case  0xA487: mov_d_addr=+Z4_Z7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K4M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA488: mov_d_addr=+Z0_Z3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV0-V3
		case  0xA489: mov_d_addr=+Z4_Z7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV4-V7		
		case  0xA682: temp=PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2),PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄZ0-Z3
		case  0xA683: temp=PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2),PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄZ4-Z7
		/************************************************C¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA684: temp=PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2),PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ0-Z3
		case  0xA685: temp=PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2),PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ4-Z7
		/************************************************D¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA686: temp=PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2),PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ0-Z3
		case  0xA687: temp=PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2),PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ4-Z7
		case  0xA688: temp=PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2),PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ0-Z3
		case  0xA689: temp=PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2),PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ4-Z7
	}	
	return temp;
}

// 7ÐÂÔö
static void SpecialTarget(void)                                      
{  
	 u16 Type_F,temp2,Data1,Data2;
	 u16 tmp =0;
	
	 Data1 =*PLC_Addr;
	 PLC_Addr++;
	 Data2 =*PLC_Addr;
	
	 temp2=Type_F=0;
	 Type_F  = (Data1 & 0xff00);
	 Type_F  |= (Data2 >> 8);
/************************************/	
	 temp2  = (Data2 << 8);
	 temp2 |=mov_d_addr=(u8)Data1;
/************************************/	
	// Type_F = 0x8480Ê±×öÈçÏÂ´¦Àí
	if((Type_F == 0x8480) || (Type_F == 0x9480) || (Type_F == 0xA480))
	{
			if(trade <= 0x000F) // 4
				tmp =0x0002;
			else if(trade <= 0x00FF) // 8
				tmp =0x0004;
			else if(trade <= 0x0FFF) // 12
				tmp =0x0006;
			else if(trade <= 0xFFFF) // 16
				tmp =0x0008;	
			else if(trade <= 0xFFFFF) // 20
				tmp =0x000A;	
			else if(trade <= 0xFFFFFF) // 24
				tmp =0x000C;	
			else if(trade <= 0xFFFFFFF) // 28
				tmp =0x000E;	
			else if(trade <= 0xFFFFFFFF) // 32
				tmp =0x0010;	
			Type_F |=tmp;	
  }
	
	switch(Type_F)
	{
		/* ½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ */
		case  0x8482: // 4
		case  0x8484: // 8
		case  0x8486: // 12
		case  0x8488: // 16
		case  0x848A: // 20
		case  0x848C: // 24
		case  0x848E: // 28
		case  0x8490: // 32
		{
			MOV_TO_K_H(Type_F,trade,*PLC_Addr);
		  PLC_Addr++;
		  Transfer_bit=1;
		  break;
    }	
		case  0x8680: PLC_RAM16(RAM_D8000_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //Ëã³öDµÄµØÖ· D8000
		case  0x8682: PLC_RAM16(RAM_T_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //Ëã³öTµÄµØÖ· 
		case  0x8684: PLC_RAM16(RAM_C_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //Ëã³öCµÄµØÖ·
		case  0x8686: PLC_RAM16(RAM_D_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //Ëã³öDµÄµØÖ· 
		case  0x8688: PLC_RAM16(RAM_D1000_ADDR+temp2+Transfer)=(u16)trade,PLC_Addr++;break; //´óÓÚµÈÓÚD1000		
		
		/************************************************KxM0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9482: // K1M0µÄV0-V3
		case  0x9484: // K2M0µÄV0-V3	
		case  0x9486: // K3M0µÄV0-V3	
		case  0x9488: // K4M0µÄV0-V3	
    {			
			mov_d_addr=+V0_V3(temp2);
		  MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100);
		  PLC_Addr++;
		  break;
		}		
		case  0x9483: // K1M0µÄV4-V7	
		case  0x9485: // K2M0µÄV4-V7	
		case  0x9487: // K3M0µÄV4-V7	
		case  0x9489: // K4M0µÄV4-V7		
		{
			mov_d_addr=+V4_V7(temp2);
		  MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100);
		  PLC_Addr++;
		  break;
		}
		
		/************************************************T¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9682: PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄV0-V3
		case  0x9683: PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄV4-V7
		/************************************************C¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9684: PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄV0-V3
		case  0x9685: PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄV4-V7
		/************************************************D¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9686: PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄV0-V3
		case  0x9687: PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄV4-V7
		case  0x9688: PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄV0-V3
		case  0x9689: PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄV4-V7
		
		/************************************************KxM0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA482: //K1M0µÄV0-V3 
		case  0xA484: //K2M0µÄV0-V3	
		case  0xA486: //K3M0µÄV0-V3	
		case  0xA488: //K4M0µÄV0-V3
    {			
			mov_d_addr=+Z0_Z3(temp2);
		  MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100);
		  PLC_Addr++;
		  break;
		}
		case  0xA483: //K1M0µÄV4-V7	
		case  0xA485: //K2M0µÄV4-V7		
		case  0xA487: //K3M0µÄV4-V7
		case  0xA489: //K4M0µÄV4-V7	
		{
			mov_d_addr=+Z4_Z7(temp2);
		  MOV_TO_K_H(Type_F,(u16)trade,PLC_D_C_T_addr(temp2)/0x100);
		  PLC_Addr++;
		  break;
		}
		/************************************************T¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA682: PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄZ0-Z3
		case  0xA683: PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄZ4-Z7
		/************************************************C¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA684: PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ0-Z3
		case  0xA685: PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ4-Z7
		/************************************************D¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA686: PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ0-Z3
		case  0xA687: PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ4-Z7
		case  0xA688: PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ0-Z3
		case  0xA689: PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2)=(u16)trade,PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ4-Z7
  }
	
	
	
}


//=======================================================================================================
// º¯ÊýÃû³Æ:  static u16  cos_value(void)	
// ¹¦ÄÜÃèÊö£º 
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  Êä³ö16Î»Êý¾Ý
// È«¾Ö±äÁ¿:  

//-------------------------------------------------------------------------------------------------------
// ÐÞ¸ÄÈË:
// ÈÕ¡¡ÆÚ:
// ±¸  ×¢: 
//-------------------------------------------------------------------------------------------------------
//=======================================================================================================
static s16 cos_value()                                      
{  
  static s16 temp; 
	 u16 Type_F,temp2,Data1,Data2;
	
	 Data1=*PLC_Addr;
	 PLC_Addr++;
	 Data2=*PLC_Addr;
	
	 temp2=Type_F=0;
	 Type_F = (Data1 & 0xff00)|(Data2 >> 8);
/************************************/	
	 temp2  = (Data2 << 8);
	 temp2 |=mov_d_addr=(u8)Data1;
/************************************/	
	switch(Type_F)
	{
		case  0x8080: //Ëã³öKÖµ
		{
			temp=temp2;                                    
			PLC_Addr++;
			break;  
		}
		case  0x8280: //Ëã³öHÖµ
		{
			temp=temp2,                                      
			PLC_Addr++;
			break; 
		}
		case  0x8482: temp=MOV_K(*PLC_Addr)&0X0000000F,Transfer_bit1=1,PLC_Addr++;break;  //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8484: temp=MOV_K(*PLC_Addr)&0X000000FF,Transfer_bit1=1,PLC_Addr++;break;  //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8486: temp=MOV_K(*PLC_Addr)&0X00000FFF,Transfer_bit1=1,PLC_Addr++;break;  //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8488: temp=MOV_K(*PLC_Addr)&0X0000FFFF,Transfer_bit1=1,PLC_Addr++;break;  //½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    	
		case  0x8680: //Ëã³öDµÄµØÖ· D8000
		{
			temp=PLC_RAM16(RAM_D8000_ADDR + temp2 + Transfer);
			PLC_Addr++;
			break;         
		}
		case  0x8682: //Ëã³öTµÄµØÖ·
		{
			temp=PLC_RAM16(RAM_T_ADDR + temp2 + Transfer);
			PLC_Addr++;
			break;         
		}			
		case  0x8684: //Ëã³öCµÄµØÖ·
		{
			temp=PLC_RAM16(RAM_C_ADDR + temp2 + Transfer);
			PLC_Addr++;
			break;         
		}
		case  0x8686: //Ëã³öDµÄµØÖ· 
		{
			temp=PLC_RAM16(RAM_D_ADDR + temp2 + Transfer);
			PLC_Addr++; 
			break;         
		}
		case  0x8688: //´óÓÚµÈÓÚD1000
		{
			temp=PLC_RAM16(RAM_D1000_ADDR + temp2 + Transfer);
			PLC_Addr++;
			break;         
		}
		 	/************************************************K¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9080: temp=temp2+D8029,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV0
		case  0x9081: temp=temp2+D8183,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV1
		case  0x9082: temp=temp2+D8185,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV2
		case  0x9083: temp=temp2+D8187,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV3
		case  0x9084: temp=temp2+D8189,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV4
		case  0x9085: temp=temp2+D8191,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV5
		case  0x9086: temp=temp2+D8193,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV6
		case  0x9087: temp=temp2+D8195,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄV7
		case  0x9280: temp=temp2+D8029,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV0
		case  0x9281: temp=temp2+D8183,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV1
		case  0x9282: temp=temp2+D8185,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV2
		case  0x9283: temp=temp2+D8187,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV3
		case  0x9284: temp=temp2+D8189,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV4
		case  0x9285: temp=temp2+D8191,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV5
		case  0x9286: temp=temp2+D8193,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV6
		case  0x9287: temp=temp2+D8195,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄV7 	
		/************************************************K1M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9482: mov_d_addr=+V0_V3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV0-V3	
		case  0x9483: mov_d_addr=+V4_V7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K2M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9484: mov_d_addr=+V0_V3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV0-V3	
		case  0x9485: mov_d_addr=+V4_V7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K3M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9486: mov_d_addr=+V0_V3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV0-V3	
		case  0x9487: mov_d_addr=+V4_V7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K4M0¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9488: mov_d_addr=+V0_V3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV0-V3	
		case  0x9489: mov_d_addr=+V4_V7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV4-V7						
		/************************************************T¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9682: temp=PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2),PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄV0-V3
		case  0x9683: temp=PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2),PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄV4-V7
		/************************************************C¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9684: temp=PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2),PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄV0-V3
		case  0x9685: temp=PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2),PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄV4-V7
		/************************************************D¼Ä´æÆ÷"V"*******************************************************************/
		case  0x9686: temp=PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2),PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄV0-V3
		case  0x9687: temp=PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2),PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄV4-V7
		case  0x9688: temp=PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+V0_V3(temp2)*2),PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄV0-V3
		case  0x9689: temp=PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+V4_V7(temp2)*2),PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄV4-V7
	
		case  0xA080: temp=temp2+D8028,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ0
		case  0xA081: temp=temp2+D8182,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ1
		case  0xA082: temp=temp2+D8184,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ2
		case  0xA083: temp=temp2+D8186,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ3
		case  0xA084: temp=temp2+D8188,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ4
		case  0xA085: temp=temp2+D8190,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ5
		case  0xA086: temp=temp2+D8192,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ6
		case  0xA087: temp=temp2+D8194,PLC_Addr++;break;//Ëã³öKµÄµØÖ·£¬µÄZ7 	
		case  0xA280: temp=temp2+D8028,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ0
		case  0xA281: temp=temp2+D8182,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ1
		case  0xA282: temp=temp2+D8184,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ2
		case  0xA283: temp=temp2+D8186,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ3
		case  0xA284: temp=temp2+D8188,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ4
		case  0xA285: temp=temp2+D8190,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ5
		case  0xA286: temp=temp2+D8192,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ6
		case  0xA287: temp=temp2+D8194,PLC_Addr++;break;//Ëã³öHµÄµØÖ·£¬µÄZ7 	
		/************************************************K1M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA482: mov_d_addr=+Z0_Z3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV0-V3	
		case  0xA483: mov_d_addr=+Z4_Z7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K2M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA484: mov_d_addr=+Z0_Z3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV0-V3	
		case  0xA485: mov_d_addr=+Z4_Z7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K3M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA486: mov_d_addr=+Z0_Z3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV0-V3	
		case  0xA487: mov_d_addr=+Z4_Z7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K4M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA488: mov_d_addr=+Z0_Z3(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV0-V3
		case  0xA489: mov_d_addr=+Z4_Z7(temp2),temp=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV4-V7		
		case  0xA682: temp=PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2),PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄZ0-Z3
		case  0xA683: temp=PLC_RAM16(RAM_T_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2),PLC_Addr++;break;//Ëã³öTµÄµØÖ·£¬µÄZ4-Z7
		/************************************************C¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA684: temp=PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2),PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ0-Z3
		case  0xA685: temp=PLC_RAM16(RAM_C_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2),PLC_Addr++;break;//Ëã³öCµÄµØÖ·£¬µÄZ4-Z7
		/************************************************D¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA686: temp=PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2),PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ0-Z3
		case  0xA687: temp=PLC_RAM16(RAM_D_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2),PLC_Addr++;break;//Ëã³öDµÄµØÖ·£¬µÄZ4-Z7
		case  0xA688: temp=PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+Z0_Z3(temp2)*2),PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ0-Z3
		case  0xA689: temp=PLC_RAM16(RAM_D1000_ADDR+PLC_D_C_T_addr(temp2)+Z4_Z7(temp2)*2),PLC_Addr++;break;//´óÓÚµÈÓÚD1000µÄZ4-Z7
	}	
	return temp;
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static u32 cos_u32_value(void) 
// ¹¦ÄÜÃèÊö£º 
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  Êä³ö32Î»Êý¾Ý
// È«¾Ö±äÁ¿:  
//-------------------------------------------------------------------------------------------------------
// ÐÞ¸ÄÈË:
// ÈÕ¡¡ÆÚ:
// ±¸  ×¢: 
//-------------------------------------------------------------------------------------------------------
//=======================================================================================================
#define  D_data  u32data.data 
static s32 cos_u32_value(void)                                      
{   
	 u16 Type_F,temp2,Data1,Data2;
	 unsigned short temp;
	 Data1=*PLC_Addr;
	 PLC_Addr++;
	 Data2=*PLC_Addr;
	 temp2=Type_F=0;
	 Type_F   = (Data1 & 0xff00);
	 Type_F  |= (Data2 >> 8);
/************************************/	
	 temp2  = (Data2 << 8);
	 temp2 |=mov_d_addr=(u8)Data1;
/************************************/
	switch(Type_F)
	{		
		case  0x8080: u32data.data1[0]=temp2,PLC_Addr++,u32data.data1[1]=cos_value(),PLC_Addr-=2;break;//Ëã³öKÖµ
		case  0x8280: u32data.data1[0]=temp2,PLC_Addr++,u32data.data1[1]=cos_value(),PLC_Addr-=2;break;//Ëã³öHÖµ
		case  0x8482: D_data=MOV_K(*PLC_Addr)&0X0000000F,Transfer_bit1=1,PLC_Addr++;break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8484: D_data=MOV_K(*PLC_Addr)&0X000000FF,Transfer_bit1=1,PLC_Addr++;break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8486: D_data=MOV_K(*PLC_Addr)&0X00000FFF,Transfer_bit1=1,PLC_Addr++;break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8488: D_data=MOV_K(*PLC_Addr)&0X0000FFFF,Transfer_bit1=1,PLC_Addr++;break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x848A: D_data=MOV_K(*PLC_Addr)&0X000FFFFF,Transfer_bit1=1,PLC_Addr++;break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x848C: D_data=MOV_K(*PLC_Addr)&0X00FFFFFF,Transfer_bit1=1,PLC_Addr++;break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x848E: D_data=MOV_K(*PLC_Addr)&0X0FFFFFFF,Transfer_bit1=1,PLC_Addr++;break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ    
		case  0x8490: D_data=MOV_K(*PLC_Addr),           Transfer_bit1=1,PLC_Addr++;break;//½øÐÐÈç K4M0 Ö®ÀàµÄ´«ËÍ   
			
		case  0x8680: D_data=PLC_RAM32(RAM_D8000_ADDR+temp2),PLC_Addr++;break;             //Ëã³öDµÄµØÖ· D8000
		case  0x8682: D_data=PLC_RAM32(RAM_T_ADDR+temp2),PLC_Addr++;break;                 //Ëã³öTµÄµØÖ· 
		case  0x8684: D_data=PLC_RAM32(RAM_C_ADDR+temp2),PLC_Addr++;break;                 //Ëã³öCµÄµØÖ·
		case  0x8686: D_data=PLC_RAM32(RAM_D_ADDR+temp2),PLC_Addr++;break;                 //Ëã³öDµÄµØÖ· 
		case  0x8688: D_data=PLC_RAM32(RAM_D1000_ADDR+temp2),PLC_Addr++;break;                 //´óÓÚµÈÓÚD1000
		case  0xA080: u32data.data1[0]=temp2+D8028,PLC_Addr++,u32data.data1[1]=cos_value()+D8029,PLC_Addr-=2;break;//Ëã³öKµÄµØÖ·£¬µÄZ0
		case  0xA081: u32data.data1[0]=temp2+D8182,PLC_Addr++,u32data.data1[1]=cos_value()+D8183,PLC_Addr-=2;break;//Ëã³öKµÄµØÖ·£¬µÄZ1
		case  0xA082: u32data.data1[0]=temp2+D8184,PLC_Addr++,u32data.data1[1]=cos_value()+D8185,PLC_Addr-=2;break;//Ëã³öKµÄµØÖ·£¬µÄZ2
		case  0xA083: u32data.data1[0]=temp2+D8186,PLC_Addr++,u32data.data1[1]=cos_value()+D8187,PLC_Addr-=2;break;//Ëã³öKµÄµØÖ·£¬µÄZ3
		case  0xA084: u32data.data1[0]=temp2+D8188,PLC_Addr++,u32data.data1[1]=cos_value()+D8189,PLC_Addr-=2;break;//Ëã³öKµÄµØÖ·£¬µÄZ4
		case  0xA085: u32data.data1[0]=temp2+D8190,PLC_Addr++,u32data.data1[1]=cos_value()+D8191,PLC_Addr-=2;break;//Ëã³öKµÄµØÖ·£¬µÄZ5
		case  0xA086: u32data.data1[0]=temp2+D8192,PLC_Addr++,u32data.data1[1]=cos_value()+D8193,PLC_Addr-=2;break;//Ëã³öKµÄµØÖ·£¬µÄZ6
		case  0xA087: u32data.data1[0]=temp2+D8194,PLC_Addr++,u32data.data1[1]=cos_value()+D8195,PLC_Addr-=2;break;//Ëã³öKµÄµØÖ·£¬µÄZ7 
		case  0xA280: u32data.data1[0]=temp2+D8028,PLC_Addr++,u32data.data1[1]=cos_value()+D8029,PLC_Addr-=2;break;//Ëã³öHµÄµØÖ·£¬µÄZ0
		case  0xA281: u32data.data1[0]=temp2+D8182,PLC_Addr++,u32data.data1[1]=cos_value()+D8183,PLC_Addr-=2;break;//Ëã³öHµÄµØÖ·£¬µÄZ1
		case  0xA282: u32data.data1[0]=temp2+D8184,PLC_Addr++,u32data.data1[1]=cos_value()+D8185,PLC_Addr-=2;break;//Ëã³öHµÄµØÖ·£¬µÄZ2
		case  0xA283: u32data.data1[0]=temp2+D8186,PLC_Addr++,u32data.data1[1]=cos_value()+D8187,PLC_Addr-=2;break;//Ëã³öHµÄµØÖ·£¬µÄZ3
		case  0xA284: u32data.data1[0]=temp2+D8188,PLC_Addr++,u32data.data1[1]=cos_value()+D8189,PLC_Addr-=2;break;//Ëã³öHµÄµØÖ·£¬µÄZ4
		case  0xA285: u32data.data1[0]=temp2+D8190,PLC_Addr++,u32data.data1[1]=cos_value()+D8191,PLC_Addr-=2;break;//Ëã³öHµÄµØÖ·£¬µÄZ5
		case  0xA286: u32data.data1[0]=temp2+D8192,PLC_Addr++,u32data.data1[1]=cos_value()+D8193,PLC_Addr-=2;break;//Ëã³öHµÄµØÖ·£¬µÄZ6
		case  0xA287: u32data.data1[0]=temp2+D8194,PLC_Addr++,u32data.data1[1]=cos_value()+D8195,PLC_Addr-=2;break;//Ëã³öHµÄµØÖ·£¬µÄZ7 				
		/************************************************K1M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA482: mov_d_addr=+DZ0_Z3(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV0-V3	
		case  0xA483: mov_d_addr=+DZ4_Z7(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000000F,PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K2M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA484: mov_d_addr=+DZ0_Z3(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV0-V3	
		case  0xA485: mov_d_addr=+DZ4_Z7(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000000FF,PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K3M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA486: mov_d_addr=+DZ0_Z3(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV0-V3	
		case  0xA487: mov_d_addr=+DZ4_Z7(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00000FFF,PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K4M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA488: mov_d_addr=+DZ0_Z3(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV0-V3
		case  0xA489: mov_d_addr=+DZ4_Z7(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0000FFFF,PLC_Addr++;break;//K4M0µÄV4-V7		
		/************************************************K5M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA48A: mov_d_addr=+DZ0_Z3(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000FFFFF,PLC_Addr++;break;//K1M0µÄV0-V3	
		case  0xA48B: mov_d_addr=+DZ4_Z7(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X000FFFFF,PLC_Addr++;break;//K1M0µÄV4-V7	
		/************************************************K6M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA48C: mov_d_addr=+DZ0_Z3(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00FFFFFF,PLC_Addr++;break;//K2M0µÄV0-V3	
		case  0xA48D: mov_d_addr=+DZ4_Z7(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X00FFFFFF,PLC_Addr++;break;//K2M0µÄV4-V7		
		/************************************************K7M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA48E: mov_d_addr=+DZ0_Z3(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0FFFFFFF,PLC_Addr++;break;//K3M0µÄV0-V3	
		case  0xA48F: mov_d_addr=+DZ4_Z7(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100)&0X0FFFFFFF,PLC_Addr++;break;//K3M0µÄV4-V7		
		/************************************************K8M0¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA490: mov_d_addr=+DZ0_Z3(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K4M0µÄV0-V3
		case  0xA491: mov_d_addr=+DZ4_Z7(temp2),D_data=MOV_K(PLC_D_C_T_addr(temp2)/0x100),PLC_Addr++;break;//K4M0µÄV4-V7	
		/************************************************T¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA682: {temp=(PLC_D_C_T_addr(temp2)+DZ0_Z3(temp2)*2);if(temp>=510) PLC_PROG_ERROR(M8067,6706),D_data=0; else D_data=PLC_RAM32(RAM_T_ADDR+temp),PLC_Addr++;}break;//Ëã³öTµÄµØÖ·£¬µÄZ0-Z3
		case  0xA683: {temp=(PLC_D_C_T_addr(temp2)+DZ4_Z7(temp2)*2);if(temp>=510) PLC_PROG_ERROR(M8067,6706),D_data=0; else D_data=PLC_RAM32(RAM_T_ADDR+temp),PLC_Addr++;}break;//Ëã³öTµÄµØÖ·£¬µÄZ4-Z7
		/************************************************C¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA684: {temp=(PLC_D_C_T_addr(temp2)+DZ0_Z3(temp2)*2);if(temp>=510) PLC_PROG_ERROR(M8067,6706),D_data=0; else D_data=PLC_RAM32(RAM_C_ADDR+temp),PLC_Addr++;}break;//Ëã³öCµÄµØÖ·£¬µÄZ0-Z3
		case  0xA685: {temp=(PLC_D_C_T_addr(temp2)+DZ4_Z7(temp2)*2);if(temp>=510) PLC_PROG_ERROR(M8067,6706),D_data=0; else D_data=PLC_RAM32(RAM_C_ADDR+temp),PLC_Addr++;}break;//Ëã³öCµÄµØÖ·£¬µÄZ4-Z7
		/************************************************D¼Ä´æÆ÷"Z"*******************************************************************/
		case  0xA686: {temp=(PLC_D_C_T_addr(temp2)+DZ0_Z3(temp2)*2);if(temp>=15998) PLC_PROG_ERROR(M8067,6706),D_data=0; else D_data=PLC_RAM32(RAM_D_ADDR+temp);PLC_Addr++;}break;//Ëã³öDµÄµØÖ·£¬µÄZ0-Z3
		case  0xA687: {temp=(PLC_D_C_T_addr(temp2)+DZ4_Z7(temp2)*2);if(temp>=15998) PLC_PROG_ERROR(M8067,6706),D_data=0; else D_data=PLC_RAM32(RAM_D_ADDR+temp);PLC_Addr++;}break;//Ëã³öDµÄµØÖ·£¬µÄZ4-Z7
		case  0xA688: {temp=(PLC_D_C_T_addr(temp2)+DZ0_Z3(temp2)*2);if(temp>=13998) PLC_PROG_ERROR(M8067,6706),D_data=0; else D_data=PLC_RAM32(RAM_D1000_ADDR+temp),PLC_Addr++;}break;//´óÓÚµÈÓÚD1000µÄZ0-Z3
		case  0xA689: {temp=(PLC_D_C_T_addr(temp2)+DZ4_Z7(temp2)*2);if(temp>=13998) PLC_PROG_ERROR(M8067,6706),D_data=0; else D_data=PLC_RAM32(RAM_D1000_ADDR+temp),PLC_Addr++;}break;//´óÓÚµÈÓÚD1000µÄZ4-Z7			
	}
	  PLC_Addr+=2;
			return D_data;
}
//=======================================================================================================
// º¯ÊýÃû³Æ: static float float_value(void)
// ¹¦ÄÜÃèÊö£º 
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  Êä³öfloatÊý¾Ý
// È«¾Ö±äÁ¿:  

//-------------------------------------------------------------------------------------------------------
// ÐÞ¸ÄÈË:
// ÈÕ¡¡ÆÚ:
// ±¸  ×¢: 
//-------------------------------------------------------------------------------------------------------
//=======================================================================================================
static float float_value(void)                                     
{  
	 u16 Type_F,temp1,temp2,Data1,Data2,Data3,Data4;
	 Data1=*PLC_Addr;
	 PLC_Addr++;
	 Data2=*PLC_Addr;
	 PLC_Addr++;
	 Data3=*PLC_Addr;
	 PLC_Addr++;
	 Data4=*PLC_Addr;
	
	 Type_F   = (Data1 & 0xff00);
	 Type_F  |= (Data2 >> 8);
/************************************/	
	 temp1  = (Data2 << 8);
	 temp1 |=(u8)Data1;
/************************************/
	 temp2  = (Data4 << 8);
	 temp2 |=(u8)Data3;
/************************************/	
	 if(Type_F == 0x8080)      u32data.data1[0]=temp1,u32data.data1[1]=temp2, FLOAT.DATA=(float)u32data.data, PLC_Addr++;//Ëã³öKÖµ
	 else if(Type_F == 0x8280) u32data.data1[0]=temp1,u32data.data1[1]=temp2, FLOAT.DATA=(float)u32data.data, PLC_Addr++;//Ëã³öHÖµ            
	 else if(Type_F == 0x8680) FLOAT.DATA=PLC_RAMfolta(RAM_D8000_ADDR+temp1),PLC_Addr++;             //Ëã³öDµÄµØÖ· D8000
	 else if(Type_F == 0x8682) FLOAT.DATA=PLC_RAMfolta(RAM_T_ADDR+temp1),PLC_Addr++;                 //Ëã³öTµÄµØÖ· 
	 else if(Type_F == 0x8684) FLOAT.DATA=PLC_RAMfolta(RAM_C_ADDR+temp1),PLC_Addr++;                 //Ëã³öCµÄµØÖ·
	 else if(Type_F == 0x8686) FLOAT.DATA=PLC_RAMfolta(RAM_D_ADDR+temp1),PLC_Addr++;                 //Ëã³öDµÄµØÖ· 
   else if(Type_F == 0x8688) FLOAT.DATA=PLC_RAMfolta(RAM_D1000_ADDR+temp1),PLC_Addr++;             //´óÓÚµÈÓÚD1000
	 return FLOAT.DATA;
}

static void RST_D(void)                                 
{  
	u8 temp,addr,l_value;
	if(PLC_ACC_BIT&0x01)
	{   
		l_value=*PLC_Addr;
		PLC_Addr++;
		addr=*PLC_Addr/0x100;
		
		if(addr==0x86)
			temp=l_value+((*PLC_Addr%0x100)*0x100),temp=0x0700+temp/2,plc_16BitBuf[temp]=0;
		else if(addr==0x88)
			temp=l_value+((*PLC_Addr%0x100)*0x100),temp=0x1000+temp/2,plc_16BitBuf[temp]=0;
		else if(addr==0x80)
			temp=l_value+((*PLC_Addr%0x100)*0x100),temp=0x1000+temp/2+1000,plc_16BitBuf[temp]=0;
		else 
	    PLC_PROG_ERROR(M8065,6501);
		
//		PLC_Addr++;
	}
	else PLC_Addr+=2;
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void target(void)
// ¹¦ÄÜÃèÊö£º ¼Ó¼õ·¨¡°Óë¡±¡°»ò¡±¡°Òì»ò¡±¹²ÓÃ¸³Öµº¯Êý	ÈçDEMOV¡¢DEADD¡¢DESUBµÈÖ¸ÁîµÄ½á¹û´«µÝ³öÈ¥
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void float_target(void)		
{ 
	u16 temp;
	temp=addr_value() ;            
	plc_16BitBuf[temp]=FLOAT.DATA1[0];
	plc_16BitBuf[temp+1]=FLOAT.DATA1[1];
	PLC_Addr+=2;
}

static void PID(void)
{
	s16 PVn;  // ²âÁ¿Öµ
	s16 SV;   // Éè¶¨Ä¿±êDesired value
	s16 Ts;   // È¡ÑùÊ±¼ä
	s32 Su;
	s16 KP; // P 
	s16 Ti; // I
	s16 KD; // D
	s16 TD; // Î¢·ÖÔöÒæ
	u32 Addr,Addr1; // µØÖ·¼ÇÂ¼
	u32 csp;        // PIDÄÚ²¿¼ÆËãµØÖ·
	if((PLC_ACC_BIT&0X01)==0X01)        //Ä¸Ïß³ÉÁ¢²»
	{
		SV=PLC_RAM16(addr_value_prog());   // Éè¶¨Öµ
		PVn=PLC_RAM16(addr_value_prog());  // ²âÁ¿Êý¾Ý
		Addr=addr_value_prog();            // ¶ÁÈ¡²ÎÊýÆðÊ¼µØÖ·
		Addr1= addr_value_prog();
		Ts=PLC_RAM16(Addr);                // È¡ÑùÊ±¼ä
		KP=PLC_RAM16(Addr+6);  // P
		Ti=PLC_RAM16(Addr+8);  // I
		KD=PLC_RAM16(Addr+10); // D
		TD=PLC_RAM16(Addr+12); // Î¢·ÖÔöÒæ
		csp=Addr+14;           // ÄÚ²¿¼ÆËãÆðÊ¼µØÖ·
		 
		PLC_RAM16(csp+14)=KP*((PLC_RAM16(csp)-PLC_RAM16(csp+2))+((Ts/Ti)*PLC_RAM16(csp))+PLC_RAM16(csp+10)); 
		
		PLC_RAM16(csp) = PLC_RAM16(csp+4) - SV;         // ¼ÆËã±¾´ÎÆ«²îÖµ    
		
		PLC_RAM16(csp+4)= PLC_RAM16(Addr+4)*PLC_RAM16(csp+6)+(1-PLC_RAM16(Addr+4))*PVn; 
		
		PLC_RAM16(csp+10)=(TD/(Ts+KD*TD))*(-2*PLC_RAM16(csp+6)+PLC_RAM16(csp+4)+PLC_RAM16(csp+8))+((KD*TD)/(Ts+KD*TD))*PLC_RAM16(csp+12);
		
		
		Su=PLC_RAM16(Addr1)+PLC_RAM16(csp+14);
		if(Su>32766)       PLC_RAM16(Addr1)=32767;
		else if(Su<-32767) PLC_RAM16(Addr1)=-32768;
		else PLC_RAM16(Addr1)= Su;
		PLC_RAM16(csp+12)=PLC_RAM16(csp+10);
		PLC_RAM16(csp+8)=PLC_RAM16(csp+6);
		PLC_RAM16(csp+6)=PLC_RAM16(csp+4);
		PLC_RAM16(csp+2)=PLC_RAM16(csp);
	}
}

/*  Read */
static void MOV(void)	          //MOV
{
	if(PLC_ACC_BIT&0X01)         // ÅÐ¶ÏÌõ¼þÂú×ã·ñ
	{
		trade=cos_value();
		target();
  }		
	else
	{
		PLC_Addr+=4;		           // Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
	}
}

static void DMOV(void)	        //µ¥¾«¶ÈÊý¾Ý´«µÝ
{  	
   if(PLC_ACC_BIT&0X01)
   trade=cos_u32_value(),D_target(); 
   else	 
   PLC_Addr+=8;		              //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
}

static void DEMOV(void)	        //µ¥¾«¶ÈÊý¾Ý´«µÝ
{  	
   if(PLC_ACC_BIT&0X01)
   trade=float_value(),float_target(); 
   else	 
   PLC_Addr+=8;		              //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
}

//======================================================================================================
// º¯ÊýÃû³Æ: static void ZRST(void) 
// ¹¦ÄÜÃèÊö£º ZRSTÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
static void ZRST(void)  
{ 
	u16 temp,temp1;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp=addr_value();
		temp1=addr_value();
		if(Flag_bit==0x00) 
		{
			for(;temp<=temp1;temp++)
			PLC_BIT_OFF(temp);
		} 
		else
		{		 
			for(;temp<=temp1;temp++)
			plc_16BitBuf[temp]=0;
		}
	}
	else PLC_Addr+=4;
}

static void MTR(void)
{
	u16 X,Y,M_Y,K_H,temp=0;
	u8 i,t;	 
	if(PLC_ACC_BIT&0X01)
	{
		X=addr_value();
		Y=addr_value();
		M_Y=addr_value();
		K_H=cos_value();
		for(i=0;i<K_H;i++)
		{
			temp=i*7;
			PLC_BIT_ON(Y+i);
			for(t=0;t<=7;t++)
			(PLC_BIT_TEST(X+t)) ? PLC_BIT_ON(M_Y+temp+t) : PLC_BIT_OFF(M_Y+temp+t);
		}
	}
	else PLC_Addr+=8;
}


static void REFF(void)
{
	 if(PLC_ACC_BIT&0X01)
		X_DIY=cos_value();
	 else 
		 X_DIY=10,PLC_Addr+=2;
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void DSQR(void)
// ¹¦ÄÜÃèÊö£º 32Î»¿ª·½¼ÆËã DSQR
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
// µ÷ÓÃÄ£¿é: 

//=======================================================================================================
static void DSQR(void)
{
   if((PLC_ACC_BIT&0X01)==0X01)
   {
  		trade=(u32)sqrt((double)cos_u32_value());
	    target();	
   } 
}

static void HSCS(void)		//¸ßËÙ¼ÆÊýÖÃÎ»
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp2==temp1)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

//======================================================================================================
// º¯ÊýÃû³Æ:  static void SQR(void)
// ¹¦ÄÜÃèÊö£º 16Î»ÓÒÒÆÎ» RCRÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void SQR(void)
{
   if((PLC_ACC_BIT&0X01)==0X01)
   {
  		trade=(u16)sqrt((double)cos_value());
	    target();	
   } 
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void DRCR(void)
// ¹¦ÄÜÃèÊö£º 32Î»ÓÒÒÆÎ» RCRÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DRCR(void)	                 
{  	
	u32 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value(); 
		temp2=cos_u32_value(); 
		trade=temp1>>temp2;
		PLC_Addr-=8;
		D_target();	
		PLC_Addr+=4;
	}
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void RCR(void)
// ¹¦ÄÜÃèÊö£º 16Î»ÓÒÒÆÎ» RCRÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void RCR(void)	                 
{  	
	u16 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value(); 
		temp2=cos_value(); 
		trade=temp1>>temp2;
		PLC_Addr-=4;
		target();	
		PLC_Addr+=2;
	}
	else PLC_Addr+=4;                       //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void DROL(void)
// ¹¦ÄÜÃèÊö£º 32Î»×óÒÆÎ» RCLÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DRCL(void)	                 
{  	
	u32 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value(); 
		temp2=cos_u32_value();  
		trade=temp1<<temp2;
		PLC_Addr-=8;       
		D_target();	
		PLC_Addr+=4;
	}
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void ROL(void)
// ¹¦ÄÜÃèÊö£º 16Î»×óÒÆÎ» RCLÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     

//=======================================================================================================
static void RCL(void)	                 
{  	
	u16 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value(); 
		temp2=cos_value(); 
		trade=temp1<<temp2;
		PLC_Addr-=4;
		target();	
		PLC_Addr+=2;
	}
	else PLC_Addr+=4;                      //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void DROR(void)
// ¹¦ÄÜÃèÊö£º 32Î»Ñ­»·ÓÒÎ» RORÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
static void DROR(void)	                 
{  	
	u32 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value(); 
		temp2=cos_u32_value(); 
		trade=ROTATE_RIGHT(temp1,32,temp2);
		PLC_Addr-=8;
		D_target();	
		PLC_Addr+=4;
	}
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void ROR(void)
// ¹¦ÄÜÃèÊö£º 16Î»Ñ­»·ÓÒÎ» RORÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void ROR(void)	                 
{  	
	u16 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value(); 
		temp2=cos_value(); 
		trade=ROTATE_RIGHT(temp1,16,temp2);
		PLC_Addr-=4;
		target();	
		PLC_Addr+=2;
	}
	else PLC_Addr+=4;                      //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ:  static void DROL(void)
// ¹¦ÄÜÃèÊö£º 32Î»Ñ­»·×óÒÆÎ» ROLÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
static void DROL(void)	                 
{  	
	u32 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value(); 
		temp2=cos_u32_value();  
		trade=ROTATE_LEFT(temp1,32,temp2);
		PLC_Addr-=8;       
		D_target();	
		PLC_Addr+=4;
	}
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void ROL(void)
// ¹¦ÄÜÃèÊö£º 16Î»Ñ­»·×óÒÆÎ» ROLÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void ROL(void)	                 
{  	
	u16 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value(); 
		temp2=cos_value(); 
		trade=ROTATE_LEFT(temp1,16,temp2);
		PLC_Addr-=4;
		target();	
		PLC_Addr+=2;
	}
	else PLC_Addr+=4;                      //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ:  static void DSWAP(void)	
// ¹¦ÄÜÃèÊö£º 32Î»ÉÏÏÂ½»»» DSWAPÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DSWAP(void)	                 
{  	
	u32 temp;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp=cos_u32_value(); 
		trade=swap_u32(temp);
		PLC_Addr-=4;
		D_target();	
	}
}
//=======================================================================================================
// º¯ÊýÃû³Æ:  static void DGBIN(void)	
// ¹¦ÄÜÃèÊö£º 16Î»ÉÏÏÂ½»»» DGBINÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DGBIN(void)	                 
{  	
	signed int temp;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp=cos_value();		  
		trade=GtoB(temp);
		D_target();		 
	}
	else PLC_Addr+=8;                      //Ã»ÓÐ¶¯×÷Ìø¹ý8²½³ÌÐò
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void GBIN(void)	
// ¹¦ÄÜÃèÊö£º 16Î»ÉÏÏÂ½»»» GBINÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void GBIN(void)	                 
{  	
	signed short int temp;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp=cos_value();		  
		trade=(u16)GtoB((unsigned int)temp);
		target();		 
	}
	else PLC_Addr+=4;                      //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
}
//=======================================================================================================
// º¯ÊýÃû³Æ:  static void DGRY(void)	
// ¹¦ÄÜÃèÊö£º 16Î»ÉÏÏÂ½»»» DGRYÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DGRY(void)	                 
{  	
	signed int temp;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp=cos_value();		  
		trade=BtoG(temp);
		D_target();		 
	}
	else PLC_Addr+=8;                      //Ã»ÓÐ¶¯×÷Ìø¹ý8²½³ÌÐò
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void GRY(void)	
// ¹¦ÄÜÃèÊö£º 16Î»ÉÏÏÂ½»»» GRYÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void GRY(void)	                 
{  	
	signed short int temp;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp=cos_value();		  
		trade=(u16)BtoG((unsigned int)temp);
		target();		 
	}
	else PLC_Addr+=4;                      //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void SWAP(void)	
// ¹¦ÄÜÃèÊö£º 16Î»ÉÏÏÂ½»»» SWAPÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void SWAP(void)	                 
{  	
	signed short int temp;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp=cos_value();	  
		trade=swap_u16(temp);
		PLC_Addr-=2;
		target();		 
	}
	else PLC_Addr+=4;                      //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void SFTR(void)	 
// ¹¦ÄÜÃèÊö£º SFTRÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
//static void SFTR(void)	                 
//{  	
//signed short int addr1,addr2,temp1,temp2,temp5,temp6,i;
//	u8 temp3,temp4;
//   if(PLC_ACC_BIT&0X01)
//   {
//		  addr1=addr_value();
//		  Flag_bit=0xff;
//		 
//		  addr2=addr_value();
//		  Flag_bit=0xff;
//		 
//		  temp1=cos_value();
//		  temp5=cos_value();
//		  temp2=temp5+temp4;
//		  temp6=temp1-temp5;
//  		for(i=0;i<temp6;i++)
//		  { 
//				(PLC_BIT_TEST(addr2+i)) ? PLC_BIT_ON(addr2+i) : PLC_BIT_OFF(addr2+i);
//			}
//			for(;i<temp1;i++)
//		  { 
//				(PLC_BIT_TEST(addr1+i)) ? PLC_BIT_ON(addr2+i) : PLC_BIT_OFF(addr2+i);
//			}
//	 }
//	 else PLC_Addr+=8;                      //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
//}



//=======================================================================================================
// º¯ÊýÃû³Æ:  static void XCH(void)	 
// ¹¦ÄÜÃèÊö£º 16Î»½»»»´«ËÍ XCHÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void XCH(void)	                 
{  	
	signed short int temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value();
		temp2=cos_value();
		PLC_Addr-=4;
		trade=temp2;
		D_target();
		trade=temp1;
		D_target();
	}
	else PLC_Addr+=4;                      //Ã»ÓÐ¶¯×÷Ìø¹ý4²½³ÌÐò
}
//=======================================================================================================
// º¯ÊýÃû³Æ:  static void DFMOV(void)	 
// ¹¦ÄÜÃèÊö£º 32Î»½»»»´«ËÍ DXCHÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
static void DXCH(void)	                 
{  	
	signed int temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value();
		temp2=cos_u32_value();
		PLC_Addr-=8;
		trade=temp2;
		D_target();
		trade=temp1;
		D_target();
	}
}
//=======================================================================================================
// º¯ÊýÃû³Æ:  static void DFMOV(void)	 
// ¹¦ÄÜÃèÊö£º 32Î»¶àµã´«ËÍ DFMOVÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
static void DFMOV(void)	               
{  	
	signed short int temp,i;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade=cos_u32_value();            //Òª´«µÝµÄÊý¾Ý
		D_target();                       //°ÑµÚÒ»¸ö´«µÝ³öÈ¥
		temp=cos_u32_value();             //            <<<-------------|
		PLC_Addr-=4;                      //PLC_Addr-=4ÊÇÎªÁËµ÷»Øµ½ÉÏÃæ |<<-----|
		for(i=1;i<temp;i++)               //                                    |
		{                                 //                                    |
			if(Transfer_bit==1)Transfer=i*32;//                                  |
			else Transfer=i*4;             //                                    |
			PLC_Addr-=4;D_target();        //PLC_Addr-=4ÊÇÎªÁË´«µÝ³öÈ¥ÒªµÄÎ»Êý	  |
		}                                 //                                    |
		PLC_Addr+=2;Transfer=0;           //PLC_Addr+=2ÊÇÎªÁËÌø¹ýÉÏÃæµ÷»ØÈ¥µÄ---|
	}
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void FMOV(void)	 
// ¹¦ÄÜÃèÊö£º 16Î»¶àµã´«ËÍ FMOVÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void FMOV(void)	             
{  	
	signed short int temp,i;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade=cos_value();                //Òª´«µÝµÄÊý¾Ý
		target();                         //°ÑµÚÒ»¸ö´«µÝ³öÈ¥
		temp=cos_value();                 //            <<<-------------|
		PLC_Addr-=2;                      //PLC_Addr-=2ÊÇÎªÁËµ÷»Øµ½ÉÏÃæ |<<-----|
		for(i=1;i<temp;i++)               //                                    |
		{                                 //                                    |
			if(Transfer_bit==1)
				Transfer=i*16;//                                  |
			else 
				Transfer=i*2;             //                                    |
			PLC_Addr-=2;
			target();          //PLC_Addr-=2ÊÇÎªÁË´«µÝ³öÈ¥ÒªµÄÎ»Êý	  |
		}                                 //                                    |
		PLC_Addr+=2;
		Transfer=0;           //PLC_Addr+=2ÊÇÎªÁËÌø¹ýÉÏÃæµ÷»ØÈ¥µÄ---|
	}
	else 
	{
		PLC_Addr+=6;                    //Ã»ÓÐ¶¯×÷Ìø¹ý6²½³ÌÐò
	}
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void FMOV(void)	 
// ¹¦ÄÜÃèÊö£º 16Î»³ÉÅú´«ËÍ BMOVÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void BMOV(void)	                 
{  	
	signed short int n,i;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
			trade=cos_value();                //Òª´«µÝµÄÊý¾Ý
			target();                         //°ÑµÚÒ»¸ö´«µÝ³öÈ¥
			n=cos_value();
		
			PLC_Addr-=2;                      //<<<---------------------------------|
			for(i = 1;i < n;i++)                
			{                                   
				if(Transfer_bit1==1)
					Transfer=i*16;                  
				else 
					Transfer=i*2;                   
				
				PLC_Addr-=4;                              
				trade=cos_value();                //Òª´«µÝµÄÊý¾Ý
				
				if(Transfer_bit==1)
					Transfer =i*16;
				else 
					Transfer =i*2;
				target();                         //°ÑµÚ´«µÝ³öÈ¥
			}         
			PLC_Addr+=2;                        //PLC_Addr+=2ÊÇÎªÁËÌø¹ýÉÏÃæµ÷»ØÈ¥µÄ-----|
			Transfer=0;             						
	}
	else 
	{
		PLC_Addr+=6;                          //°´¼üÃ»°´ÏÂ¾ÍÌø¹ý6²½³ÌÐò
	}
}

static void DCML(void)	                 //32Î»Êý¾ÝÈ¡·´
{  	
	s32 temp1;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value();
		trade=~temp1;
		D_target();
	}
	else PLC_Addr+=8;                     //Ìø¹ý8²½³ÌÐò
}

static void CML(void)	                    //Êý¾ÝÈ¡·´
{  	
	signed short int temp1;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value();
		trade=~temp1;
		target();
	}
	else PLC_Addr+=4;                   //Ìø¹ý4²½³ÌÐò
}


u16 bcd[4]={0x1,0x10,0x100,0x1000};
static void SMOV(void)	          //16Î»±È½Ï´«ËÍÖ¸Áî
{ 
	u16 temp1,temp2,temp3,temp4,temp5,temp6;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value();
		temp2=cos_value();
		temp3=cos_value();
		temp4=addr_value();
		temp5=cos_value();
		temp1%=bcd[temp2];
		for(temp6=0;temp6<temp3;temp6++)
		{ 
			temp2--;temp5--;
			plc_16BitBuf[temp4]|=(temp1/bcd[temp2])*bcd[temp5];
			if((temp2==1)&&(temp5==1))plc_16BitBuf[temp4]|=temp1%0x10*bcd[temp5], temp6=temp3+1;
			else temp1%=bcd[temp2];
		}
	}
	else PLC_Addr+=10;              //Ìø¹ý10²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ: static void TZCP(void)
// ¹¦ÄÜÃèÊö£ºTZCPÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void TZCP(void)
{
	u16 h,min,s,temp,temp1,temp3,temp4,h1,min1,s1;
	if((PLC_ACC_BIT&0X01)==0X01)
	{	
		temp3=addr_value();               //S1 ÇøÓò±È½ÏÏÂÏÞÖµ
		h=plc_16BitBuf[temp3];
		min=plc_16BitBuf[temp3+1];
		s=plc_16BitBuf[temp3+2];
		
		temp4=addr_value();               //S2 ÇøÓò±È½ÏÉÏÏÞÖµ
		h1=plc_16BitBuf[temp4];
		min1=plc_16BitBuf[temp4+1];
		s1=plc_16BitBuf[temp4+2];
		
		temp=addr_value();                //S3 Ê±¼ä±È½ÏÖµ
		
		temp1=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp1);PLC_BIT_OFF(temp1+1);PLC_BIT_OFF(temp1+2);  
		if((h>=plc_16BitBuf[temp])&&(min>=plc_16BitBuf[temp+1])&&(s>plc_16BitBuf[temp+2]))
		{PLC_BIT_ON(temp1);}
		else if(((h<=plc_16BitBuf[temp])&&(min<=plc_16BitBuf[temp+1])&&(s<=plc_16BitBuf[temp+1]))&&((h1>=plc_16BitBuf[temp])&&(min1>=plc_16BitBuf[temp+1])&&(s1>=plc_16BitBuf[temp+2])))
		{PLC_BIT_ON(temp1+1);}
		else if((h1<=plc_16BitBuf[temp])&&(min1<=plc_16BitBuf[temp+1])&&(s1<plc_16BitBuf[temp+2]))
		{PLC_BIT_ON(temp1+2);}
	}
}

static void EZCP(void)	          //16Î»±È½Ï´«ËÍÖ¸Áî
{ 
	float temp1,temp2,temp3;u32 temp4;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=float_value();
		temp2=float_value();
		temp3=float_value();
		temp4=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp4);PLC_BIT_OFF(temp4+1);PLC_BIT_OFF(temp4+2);
		if(temp1>temp3)       PLC_BIT_ON(temp4+0); 
		else if((temp1<=temp3)&&(temp3<=temp2)) PLC_BIT_ON(temp4+1);
		else if(temp2<temp3)  PLC_BIT_ON(temp4+2); 
	}
	else PLC_Addr+=16;              //Ìø¹ý16²½³ÌÐò
}

static void DZCP(void)	          //16Î»±È½Ï´«ËÍÖ¸Áî
{ 
	s32 temp1,temp2,temp3,temp4;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value();
		temp2=cos_u32_value();
		temp3=cos_u32_value();
		temp4=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp4);PLC_BIT_OFF(temp4+1);PLC_BIT_OFF(temp4+2);
		if(temp1>temp3)       PLC_BIT_ON(temp4); 
		else if((temp1<=temp3)&&(temp3<=temp2)) PLC_BIT_ON(temp4+1);
		else if(temp2<temp3)  PLC_BIT_ON(temp4+2); 
	}
	else PLC_Addr+=16;              //Ìø¹ý16²½³ÌÐò
}

static void ZCP(void)	            //16Î»±È½Ï´«ËÍÖ¸Áî
{ 
	signed short int temp1,temp2,temp3,temp4;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value();
		temp2=cos_value();
		temp3=cos_value();
		temp4=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp4);PLC_BIT_OFF(temp4+1);PLC_BIT_OFF(temp4+2);
		if(temp1>temp3)       PLC_BIT_ON(temp4); 
		else if((temp1<=temp3)&&(temp3<=temp2)) PLC_BIT_ON(temp4+1);
		else if(temp2<temp3)  PLC_BIT_ON(temp4+2); 
	}
	else 
	{
		PLC_Addr+=8;              //Ìø¹ý8²½³ÌÐò
	}
}
//======================================================================================================
// º¯ÊýÃû³Æ: static void TCMP(void)
// ¹¦ÄÜÃèÊö£ºTCMPÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void TCMP(void)
{   
	u16 h,min,s,temp,temp1;
	if((PLC_ACC_BIT&0X01)==0X01)
	{	
		h=cos_value();min=cos_value();s=cos_value();
		temp=addr_value();
		temp1=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp1);PLC_BIT_OFF(temp1+1);PLC_BIT_OFF(temp1+2);  
		if((h>=plc_16BitBuf[temp])&&(min>=plc_16BitBuf[temp+1])&&(s>plc_16BitBuf[temp+2]))
		{PLC_BIT_ON(temp1);}
		else if((h==plc_16BitBuf[temp])&&(min==plc_16BitBuf[temp+1])&&(s==plc_16BitBuf[temp+2]))
		{PLC_BIT_ON(temp1+1);}
		else if((h<=plc_16BitBuf[temp])&&(min<=plc_16BitBuf[temp+1])&&(s<plc_16BitBuf[temp+2]))
		{PLC_BIT_ON(temp1+2);}
	}
	else PLC_Addr+=10;
}

//======================================================================================================
// º¯ÊýÃû³Æ: static void ECMP(void)
// ¹¦ÄÜÃèÊö£ºECMPÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void ECMP(void)	          //¸¡µã±È½Ï´«ËÍÖ¸Áî
{ 
	signed short int temp3;
	static float temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{	
		temp1=float_value();
		temp2=float_value();
		temp3=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp3);PLC_BIT_OFF(temp3+1);PLC_BIT_OFF(temp3+2);
		if(temp1>temp2)       PLC_BIT_ON(temp3); 
		else if(temp1==temp2) PLC_BIT_ON(temp3+1);
		else if(temp1<temp2)  PLC_BIT_ON(temp3+2); 
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ: static void DCMP(void)
// ¹¦ÄÜÃèÊö£ºDCMPÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DCMP(void)	          //32Î»±È½Ï´«ËÍÖ¸Áî
{ 
	signed short int temp3;
	static int temp1,temp2;
	if(PLC_ACC_BIT&0X01)
	{	
		temp1=cos_u32_value();
		temp2=cos_u32_value();
		temp3=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp3);PLC_BIT_OFF(temp3+1);PLC_BIT_OFF(temp3+2);
		if(temp1>temp2)       PLC_BIT_ON(temp3+0); 
		else if(temp1==temp2) PLC_BIT_ON(temp3+1);
		else if(temp1<temp2)  PLC_BIT_ON(temp3+2); 
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

static void DCMPP(void)	  
{ 
	signed short int temp3;
	static int temp1,temp2;
	if(PLC_LDP_TEST())        //ÉÏÉýÑØÅÐ¶Ï
	{ 
		temp1=cos_u32_value();
		temp2=cos_u32_value();
		temp3=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp3);PLC_BIT_OFF(temp3+1);PLC_BIT_OFF(temp3+2);
		if(temp1>temp2)       PLC_BIT_ON(temp3+0); 
		else if(temp1==temp2) PLC_BIT_ON(temp3+1);
		else if(temp1<temp2)  PLC_BIT_ON(temp3+2);  
	}
	else
	PLC_Addr+=12;		         //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
}
//======================================================================================================
// º¯ÊýÃû³Æ: static void CMP(void)
// ¹¦ÄÜÃèÊö£ºCMPÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void CMP(void)	          //16Î»±È½Ï´«ËÍÖ¸Áî
{ 
	signed short int temp1,temp2,temp3;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value();
		temp2=cos_value();
		temp3=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp3);PLC_BIT_OFF(temp3+1);PLC_BIT_OFF(temp3+2);
		if(temp1>temp2)       PLC_BIT_ON(temp3); 
		else if(temp1==temp2) PLC_BIT_ON(temp3+1);
		else if(temp1<temp2)  PLC_BIT_ON(temp3+2); 	 
	}
	else PLC_Addr+=6;              //Ìø¹ý6²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ: static void CMP_P(void)
// ¹¦ÄÜÃèÊö£ºCMPPÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void CMPP(void)	  
{ 
	signed short int temp1,temp2,temp3;
	if(PLC_LDP_TEST())                       //ÉÏÉýÑØÅÐ¶Ï
	{ 
		temp1=cos_value();
		temp2=cos_value();
		temp3=addr_value();Flag_bit=0XFF;
		PLC_BIT_OFF(temp3);PLC_BIT_OFF(temp3+1);PLC_BIT_OFF(temp3+2);
		if(temp1>temp2)       PLC_BIT_ON(temp3); 
		else if(temp1==temp2) PLC_BIT_ON(temp3+1);
		else if(temp1<temp2)  PLC_BIT_ON(temp3+2); 	 
	}
	else
	PLC_Addr+=6;		                          //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
}


static void DINC(void)	         //32Î»Âß¼­ÔËËã ¼Ó1Ö¸Áî
{ 
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade=(u32)cos_u32_value()+1;
		PLC_Addr-=4;
		D_target();
	}
	else PLC_Addr+=4;              //Ìø¹ý4²½³ÌÐò
}

static void DINC_P(void)	  //CALLP
{ 
	if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR)==off)//ÉÏÉýÑØÅÐ¶Ï
	{ 
		if(PLC_ACC_BIT&0X01)			                      //µ±Ç°ÖµÅÐ¶Ï
		{
			PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);
			trade=(u32)cos_u32_value()+1;
			PLC_Addr-=4;
			trade++;
			D_target();
		}
		else PLC_Addr+=4;
	}
	else
	{
		if(!((PLC_ACC_BIT&0x01)==0x01))						 //µ±Ç°ÖµÅÐ¶Ï
		PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);//
		PLC_Addr+=4;		                           //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
	} 
}

static void INC(void)	            //Âß¼­ÔËËã ¼Ó1Ö¸Áî
{ 
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade=cos_value();
		PLC_Addr-=2;
		trade++;
		target();
	}
	else PLC_Addr+=2;              //Ìø¹ý2²½³ÌÐò
}

static void INCP(void)	  //INCP
{ 
	if(PLC_LDP_TEST())//ÉÏÉýÑØÅÐ¶Ï
	{ 
		trade=cos_value();
		PLC_Addr-=2;
		trade++;
		target();
	}
	else
	{
		PLC_Addr+=2;		                            //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
	} 
}

static void DDEC(void)                             //32Î»Âß¼­ÔËËã ¼õ1Ö¸Áî
{
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade=cos_u32_value()-1;
		PLC_Addr-=4;
		D_target();
	}
	else PLC_Addr+=4;              //Ìø¹ý4²½³ÌÐò
}

static void DEC(void)             //Âß¼­ÔËËã ¼õ1Ö¸Áî
{
	if(PLC_ACC_BIT&0X01)
	{
		trade=cos_value()-1;
		PLC_Addr-=2;
		target();
	}
	else PLC_Addr+=2;              //Ìø¹ý2²½³ÌÐò
}

static void DECP(void)	          //INCP
{ 
	if(PLC_LDP_TEST())              //ÉÏÉýÑØÅÐ¶Ï
	{ 
		trade=cos_value()-1;
		PLC_Addr-=2;
		target();
	}
	else
	PLC_Addr+=2;		                           //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
}

static void DNEG(void)                             //32Î»Âß¼­ÔËËã
{
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade=0-cos_u32_value();
		PLC_Addr-=4;
		D_target();		 
	}
	else PLC_Addr+=4;              //Ìø¹ý4²½³ÌÐò
}

static void NEG(void)                             //Âß¼­ÔËËã
{
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade=0-cos_value();
		PLC_Addr-=2;
		target();
	}
	else PLC_Addr+=2;              //Ìø¹ý2²½³ÌÐò
}

static void DWAND(void)	                          //Âß¼­ÔËËã¡°Óë¡±
{ 
	u32 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value();
		temp2=cos_u32_value();;
		trade=temp1&temp2;
		D_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

static void WAND(void)	                          //Âß¼­ÔËËã¡°Óë¡±
{ 
	signed short int temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value();
		temp2=cos_value();
		trade=temp1&temp2;
		target();
	}
	else PLC_Addr+=6;              //Ìø¹ý6²½³ÌÐò
}

static void DWOR(void)	                           //Âß¼­ÔËËã¡°»ò¡±
{  
	u32 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value();
		temp2=cos_u32_value();;
		trade=temp1|temp2;
		D_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

static void WOR(void)	                           //Âß¼­ÔËËã¡°»ò¡±
{  
	signed short int temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_value();
		temp2=cos_value();
		trade=temp1|temp2;
		target();
	}
	else PLC_Addr+=6;              //Ìø¹ý6²½³ÌÐò
}

static void DWXOR(void)	                          //Âß¼­ÔËËã¡°Òì»ò¡±
{ 
	u32 temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1=cos_u32_value();
		temp2=cos_u32_value();
		trade=temp1^temp2;
		D_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

static void WXOR(void)	                          //Âß¼­ÔËËã¡°Òì»ò¡±
{ 
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade=cos_value()^cos_value();
		target();
	}
	else PLC_Addr+=6;              //Ìø¹ý6²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ: static void TADD(void)
// ¹¦ÄÜÃèÊö£ºTADDÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void TADD(void)
{  
	u16 temp,temp1,temp2;
	if(PLC_ACC_BIT&0X01)
	{ 
		temp1=addr_value();              
		temp2=addr_value();  
		temp=addr_value();
		plc_16BitBuf[temp]=plc_16BitBuf[temp1]+plc_16BitBuf[temp2];
		plc_16BitBuf[temp+1]=plc_16BitBuf[temp1+1]+plc_16BitBuf[temp2+1];
		plc_16BitBuf[temp+2]=plc_16BitBuf[temp1+2]+plc_16BitBuf[temp2+2];
	}
}
void MEAN(void)
{
	u16 temp,temp2;uint64_t data;u32 temp1;
	if(PLC_ACC_BIT&0X01)
	{ 
		temp1=addr_value_prog();             
		PLC_Addr+=2;        //Ð©Ìø¹ýÊä³ö  
		temp2=cos_value();
		if(Flag_bit==0xff)  //ÊÇ²»ÊÇK4M0Ö®ÀàµÄ¼Ä´æÆ÷
		{
			for(temp=0;temp<temp2;temp++)
			{data+=PLC_RAM16(temp1+temp*2);}
			PLC_Addr-=4;        //Ìø»ØÊä³ö
		}
		else
		{  
			data=(u16)temp1;
			PLC_Addr-=4;   //»ØÌø
			for(temp=1;temp<temp2;temp++)
			{ 
				PLC_Addr-=2;
				Transfer=temp*16;
				data+=addr_value_prog();
			}
			Flag_bit=0xff;
		}
		trade=data/temp2;
		target();
		PLC_Addr+=2;        
	}
	else PLC_Addr+=6;
}
//=======================================================================================================
// º¯ÊýÃû³Æ:  static void ADD(void)	 
// ¹¦ÄÜÃèÊö£º 16Î»½»»»´«ËÍ ADDÖ¸Áî  ¼Ó·¨
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
static void ADD(void)	   
{ 
	if(PLC_ACC_BIT&0X01)
	{
		trade=cos_value()+cos_value();
		target();
	}
	else PLC_Addr+=6;              //Ìø¹ý6²½³ÌÐò
}
//=======================================================================================================
// º¯ÊýÃû³Æ:  static void ALT(void)	 
// ¹¦ÄÜÃèÊö£º 16Î»½»»»´«ËÍ ALTÖ¸Áî
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
static void ALT(void)	                 
{  	
	signed int temp;
	if(PLC_ACC_BIT&0X01)
	{
		temp=addr_value(); 
		if(PLC_BIT_TEST(temp))
		PLC_BIT_OFF(temp);
		else
		PLC_BIT_ON(temp);
	}
	else PLC_Addr+=2;                      //Ã»ÓÐ¶¯×÷Ìø¹ý2²½³ÌÐò
}

// ²Î¿¼
//static void ZCP(void)	            //16Î»±È½Ï´«ËÍÖ¸Áî
//{ 
//	signed short int temp1,temp2,temp3,temp4;
//	if((PLC_ACC_BIT&0X01)==0X01)
//	{
//		temp1=cos_value();
//		temp2=cos_value();
//		temp3=cos_value();
//		temp4=addr_value();Flag_bit=0XFF;
//		PLC_BIT_OFF(temp4);PLC_BIT_OFF(temp4+1);PLC_BIT_OFF(temp4+2);
//		if(temp1>temp3)       PLC_BIT_ON(temp4); 
//		else if((temp1<=temp3)&&(temp3<=temp2)) PLC_BIT_ON(temp4+1);
//		else if(temp2<temp3)  PLC_BIT_ON(temp4+2); 
//	}
//	else 
//	{
//		PLC_Addr+=8;              //Ìø¹ý8²½³ÌÐò
//	}
//}
static void FROM(void)	                 
{  
		if(PLC_ACC_BIT&0X01)
	{	
			PLC_Addr+=8;                      //Ã»ÓÐ¶¯×÷Ìø¹ý8²½³ÌÐò
	}	
		else 
	{
		PLC_Addr+=8;                      //Ã»ÓÐ¶¯×÷Ìø¹ý8²½³ÌÐò
	}		
}
static void TO(void)	                 
{ 
		if(PLC_ACC_BIT&0X01)
	{	
				PLC_Addr+=8;                      //Ã»ÓÐ¶¯×÷Ìø¹ý8²½³ÌÐò
	}	
		else 
	{
		PLC_Addr+=8;                      //Ã»ÓÐ¶¯×÷Ìø¹ý8²½³ÌÐò
	}			
}
//=======================================================================================================
// º¯ÊýÃû³Æ:  RS
// ¹¦ÄÜÃèÊö£º RS  S. m D. n £»SºÍm±íÊ¾·¢ËÍÊý¾ÝµØÖ·ºÍµãÊý£» DºÍn±íÊ¾½ÓÊÕÊý¾ÝµØÖ·ºÍµãÊý
// Êä¡¡Èë:  
// Êä¡¡³ö:    
// È«¾Ö±äÁ¿:  
// µ÷ÓÃÄ£¿é: 
// ±¸  ×¢:  °ÑRS¸ÄÔì³ÉÀàËÆADPRWÖ¸ÁîµÄModbus¹¦ÄÜ,ÊµÏÖModbusÖ÷»úÄ£Ê½

// ADPRW S. S1. S2. S3. S4./D. £» S. ×ÓÕ¾µØÖ·£¬S1. ¹¦ÄÜÂë£¬S2. S3. ·¢ËÍÊý¾ÝµØÖ·ºÍµãÊý ,S4/D ½ÓÊÕÊý¾ÝµØÖ·»òÕßÊý¾Ý 

// 1¡¢Ö÷´ÓÄ£Ê½ÇÐ»»         D8120
// 2¡¢×ÓÕ¾ºÅ              D8121

// 3¡¢Ö¸ÁîÖ´ÐÐ½áÊø        M8122  ->M8180

// 4¡¢ÖØÊÔ´ÎÊý            D8126  ->D8132
// 5¡¢·¢ÉúÖØÊÔ            M8153  ->M8128

// 6¡¢MODBUSÍ¨ÐÅ·¢Éú³ö´í  D8152 M8152  ->D8125	 M8125	

// 7¡¢·¢Éú³¬Ê±            M8129  ->M8129	
    			
//=======================================================================================================

static void RS(void)	                 
{  
	if(PLC_ACC_BIT&0X01)
	{
		uint8_t ch =0;
		
		if( HS_MOD1_MODE ==1) // µÚ1Â·modbusÖ÷»úÄ£Ê½
			ch =0;			
		else if(HS_MOD2_MODE ==1) // µÚ2Â·modbusÖ÷»úÄ£Ê½
			ch =1;
		
    // ³¬Ê±´¦Àí£¬ÖØÊÔ´ÎÊý´¦Àí£¬
		if(g_tModH[ch].txStatus == 1) // Èç¹ûÓÐ·¢ËÍ²Ù×÷£¬ÐèÒªÅÐ¶Ï×ÓÕ¾·¢ËÍÊÇ·ñ³¬Ê±
		{
			 if( ((g_tModH[ch].fAck & 0x01) !=0x01) && ((g_tModH[ch].fAck & 0x02) !=0x02)) // ÎÞÓ¦´ð²¢ÇÒÓ¦´ðÎÞ³¬Ê±£¬ÔòÖ±½ÓÌø³ö
				 return;
			 
			 g_tModH[ch].txStatus =0; 			 
			
        if((g_tModH[ch].fAck & 0x0E)) // Ó¦´ð³ö´í£¨³¤¶È¡¢CRC¡¢³¬Ê±£©
			  {
					 g_tModH[ch].fAck &= ~0x0E;
					
					 g_tModH[ch].retryCnt ++; // ÖØÊÔ´ÎÊýÀÛ¼Ó
					
				    /* ÖØÊÔ´¦Àí */
					  D8132 =(D8132 > 20)? 20 : D8132; // ×î´óÖØÊÔ´ÎÊýÏÞÖÆ		
					
					  if(g_tModH[ch].retryCnt <= D8132)
					  {							  
								PLC_BIT_ON(M8128); // ±ê¼Ç·¢ÉúÖØÊÔ,¹©ÌÝÐÎÍ¼ÉÏ²é¿´							
							  goto jumpLabel;							
						}
						else  // ÖØÊÔ´ÎÊý³¬Éè¶¨Öµ£¬Ôò·ÅÆú´Î²Ù×÷
						{
							  g_tModH[ch].retryCnt =0; // ÀÛ¼ÆÖØÊÔ´ÎÊýÇåÁã								
								PLC_BIT_ON(M8180);       // ±ê¼ÇÖ´ÐÐ½áÊø								
								PLC_BIT_ON(M8125);       // Í¨ÐÅ³ö´í
							  D8125 = 8125;            // Í¨Ñ¶³ö´í´úºÅ							
						    PLC_BIT_ON(M8129);       // ±ê¼Ç·¢Éú³¬Ê±									
                PLC_BIT_OFF(M8128);      // ·¢ÉúÖØÊÔÇåÁã												
                return;							
						}				
				}	
		}
		
		// µÚÒ»´ÎÖ´ÐÐ»òÕßÕý³£Ö´ÐÐ½áÊø
    g_tModH[ch].retryCnt =0; // ÀÛ¼ÆÖØÊÔ´ÎÊýÇåÁã	
		PLC_BIT_OFF(M8125);      // Í¨Ñ¶³ö´íÇåÁã
		D8125 =0;                // Í¨Ñ¶³ö´í´úÂëÇåÁã			
		PLC_BIT_OFF(M8129);      // ·¢Éú³¬Ê±ÇåÁã				
		PLC_BIT_OFF(M8128);      // ·¢ÉúÖØÊÔÇåÁã		
		
		/* ´«ÈË¼Ç£¬20170212ÐÞ¸Ä */
		if( (g_tModH[ch].fAck & 0x01) ==0x01) // Õý³£Ö´ÐÐ½áÊø	
    {			
		  g_tModH[ch].fAck &=~0x01;
			PLC_BIT_ON(M8180);                  // ±ê¼ÇÖ´ÐÐ½áÊø
			return;
    }	
	  PLC_BIT_OFF(M8180);                   // Ö´ÐÐ½áÊøÇåÁã
		
		g_tModH[ch].slaveAddr = HS_MOD_SAVLE_ADDR;  // ×ÓÕ¾ºÅ		
		g_tModH[ch].funCode=cos_value();            // ¹¦ÄÜÂë  
		g_tModH[ch].addr=cos_value();               // ¶ÔÏóµÄµØÖ·
		g_tModH[ch].num=cos_value();                // ²Ù×÷µÄÊýÁ¿
		//place=addr_value(); 
		g_tModH[ch].place=cos_value();              // ´æ·ÅÊý¾ÝÎ»ÖÃ»òÕß·¢ËÍÊý¾ÝÎ»ÖÃ 
		
jumpLabel:	// ÖØÊÔ	
	  ModHostMode_SendDeal(ch,g_tModH[ch].slaveAddr,g_tModH[ch].funCode, 
													g_tModH[ch].addr, g_tModH[ch].num,g_tModH[ch].place);		
	
	}
	else 
	{
		PLC_Addr+=8;                      //Ã»ÓÐ¶¯×÷Ìø¹ý8²½³ÌÐò
	}
}


//======================================================================================================
// º¯ÊýÃû³Æ: static void TRD(void)
// ¹¦ÄÜÃèÊö£ºTRDÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void TRD(void)
{
	u16 temp;
	if(PLC_ACC_BIT&0X01)
	{
		temp=addr_value();
		// ´«ÈË¼Ç£¬20180524ÐÞ¸Ä
		plc_16BitBuf[temp] =D8018; // Äê
		plc_16BitBuf[temp+1] =D8017; // ÔÂ
		plc_16BitBuf[temp+2] =D8016; // ÈÕ
		plc_16BitBuf[temp+3] =D8015; // Ê±
		plc_16BitBuf[temp+4] =D8014; // ·Ö
		plc_16BitBuf[temp+5] =D8013; // Ãë
		plc_16BitBuf[temp+6] =D8019; // ÐÇÆÚ
	}
	else PLC_Addr+=2;              //Ìø¹ý2²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ: static void TWR(void)
// ¹¦ÄÜÃèÊö£ºTWRÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void TWR(void)
{
	u16 temp;
	if(PLC_ACC_BIT&0X01)
	{
		temp=addr_value();
		
#if RTC_FUNC
		RTC_Set(plc_16BitBuf[temp],plc_16BitBuf[temp+1],plc_16BitBuf[temp+2],plc_16BitBuf[temp+3],plc_16BitBuf[temp+4],plc_16BitBuf[temp+5]);
#endif
		
	}
	else PLC_Addr+=2;              //Ìø¹ý2²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ: static void TSUB(void)
// ¹¦ÄÜÃèÊö£ºTSUBÖ¸Áîº¯Êý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void TSUB(void)
{
	u16 temp,temp1,temp2;
	if(PLC_ACC_BIT&0X01)
	{
		temp1=addr_value();  
		temp2=addr_value();  
		temp=addr_value();
		plc_16BitBuf[temp]=plc_16BitBuf[temp1]-plc_16BitBuf[temp2];
		plc_16BitBuf[temp+1]=plc_16BitBuf[temp1+1]-plc_16BitBuf[temp2+1];
		plc_16BitBuf[temp+2]=plc_16BitBuf[temp1+2]-plc_16BitBuf[temp2+2];
	}
}

static void SUB(void)	   //¼õ·¨
{ 
	if(PLC_ACC_BIT&0X01)
	{
		PLC_Err=PLC_Addr;
		trade=cos_value()-cos_value();
		target();
	} 
	else PLC_Addr+=6;              //Ìø¹ý6²½³ÌÐò
}

static void DBCD(void)	            //¶þ½øÖÆ×ª»»DBCD
{ 
	signed int can1,add1,add2,add3,add4,buffer1,buffer2,buffer3,buffer4;
	if(PLC_ACC_BIT&0X01)
	{
		PLC_Err=PLC_Addr;
		can1=cos_u32_value();
		add1=can1%10;
		add2=can1/10;
		add2=add2%10;
		add3=can1/100;
		add3=add3%10;
		add4=can1/1000;
		add4=add4%10;  
		
		buffer1=can1/10000;
		buffer1=buffer1%10;
		
		buffer2=can1/100000;
		buffer2=buffer2%10;
		
		buffer3=can1/1000000;
		buffer3=buffer3%10;
		
		buffer4=can1/10000000;
		buffer4=buffer4%10;
		
		trade=buffer4*16*256*65536+buffer3*256*65536+buffer2*16*65536+buffer1*65536+add4*16*256+add3*256+add2*16+add1;
		D_target();
	}
	else PLC_Addr+=8;              //Ìø¹ý4²½³ÌÐò
}

static void BCD(void)	            //¶þ½øÖÆ×ª»»BCD
{ 
	signed short Ia, Ic;
	if((PLC_ACC_BIT&0X01)==0X01)
	{ 
		PLC_Err=PLC_Addr;
		Ic = cos_value();
		Ia   = (Ic / 1000) << 12;
		Ic  %= 1000;
		Ia  |= (Ic / 100 ) << 8;
		Ic  %= 100;
		Ia  |= (Ic / 10 ) << 4;
		Ic  %= 10;
		Ia  |=  Ic;
		trade=Ia;
		target();
	}
	else PLC_Addr+=4;              //Ìø¹ý4²½³ÌÐò
}

static void DBIN(void)	         //¶þ½øÖÆ×ª»»DBIN
{ 
	signed int can1,add1,add2,add3,add4,buffer1,buffer2,buffer3,buffer4;
	if(PLC_ACC_BIT&0X01)
	{  
		PLC_Err=PLC_Addr;
		can1=cos_u32_value();
		add1=can1%16;
		add2=can1/16;
		add2=add2%16;
		add3=can1/256;
		add3=add3%16;
		add4=can1/(16*256);
		add4=add4%16;
		
		can1=can1/65536;
		buffer1=can1%16;
		buffer2=can1/16;
		buffer2=buffer2%16;
		buffer3=can1/256;
		buffer3=buffer3%16;
		buffer4=can1/(16*256);
		buffer4=buffer4%16;
		
		trade=buffer4*10000000+buffer3*1000000+buffer2*100000+buffer1*10000+add4*1000+add3*100+add2*10+add1;
		
		D_target();
	}
	else PLC_Addr+=8;              //Ìø¹ý4²½³ÌÐò
}

static void BIN(void)	            //¶þ½øÖÆ×ª»»BIN
{ 
	signed short Ia, Ic;
	if((PLC_ACC_BIT&0X01)==0X01)
	{	
		PLC_Err=PLC_Addr;
		Ic = cos_value();
		Ia   = ((Ic >> 12) & 0x0f) * 1000;
		Ia  += ((Ic >> 8 ) & 0x0f) * 100;
		Ia  += ((Ic >> 4 ) & 0x0f) * 10;
		Ia  +=   Ic        & 0x0f;
		trade=Ia;
		target();
	}
	else PLC_Addr+=4;              //Ìø¹ý4²½³ÌÐò
}
 
static void MUL(void)	 //³Ë·¨
{ 
	signed int temp1,temp2;u32 temp3;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		PLC_Err=PLC_Addr;
		temp1=cos_value();
		temp2=cos_value();
		temp3=addr_value_prog(); 
		PLC_RAM32(temp3)=temp1*temp2;
	}
	else PLC_Addr+=6;              //Ìø¹ý6²½³ÌÐò
}
 

static void DIV(void)	 //³ý·¨
{  
	signed short int temp1,temp2,temp3;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		PLC_Err=PLC_Addr;
		temp1=cos_value();
		temp2=cos_value();
		temp3=addr_value();
		plc_16BitBuf[temp3]=temp1/temp2;
		plc_16BitBuf[temp3+1]=temp1%temp2;
	}
	else PLC_Addr+=6;              //Ìø¹ý6²½³ÌÐò
}

static void DADD(void)
{
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		PLC_Err=PLC_Addr;
		trade=cos_u32_value()+cos_u32_value();
		D_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

static void DSUB(void)
{
	if((PLC_ACC_BIT&0X01)==0X01)
	{  
		PLC_Err=PLC_Addr;
		trade=cos_u32_value()-cos_u32_value();
		D_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

/* ´«ÈË¼Ç£¬20170529ÐÞ¸´ */
static void DMUL(void)    
{	 
	if(PLC_ACC_BIT&0X01)
	{
	  uint16_t index;		
		u64data.data=(int64_t)(cos_u32_value()*cos_u32_value()); // Ð©´æ·Å64Î»¹²Í¬Ìå
		index=addr_value();  // ´æ·ÅµÄÎ»ÖÃ
		PLC_Addr+=2;               
		plc_16BitBuf[index] = u64data.data1[0]; // Êä³ö
		plc_16BitBuf[index + 1] = u64data.data1[1]; 
		plc_16BitBuf[index + 2] = u64data.data1[2]; 
		plc_16BitBuf[index + 3] = u64data.data1[3];	
	}
	else
	{
		PLC_Addr+=12; // Ìø¹ý12²½³ÌÐò
	}
}


/* ´«ÈË¼Ç£¬20170529ÐÞ¸´ */
static void DDIV(void)
{
	if(PLC_ACC_BIT&0X01)
	{
		int32_t divisor,dividend;
		uint16_t index;
		
		divisor = cos_u32_value();             
		dividend = cos_u32_value();		
		
		u32data.data =divisor / dividend; // ÉÌ
		u32data1.data =divisor % dividend; // ÓàÊý
		
		index =addr_value(); // ´æ·ÅµÄÎ»ÖÃ
		PLC_Addr+=2;                         
		plc_16BitBuf[index] = u32data.data1[0]; // Êä³ö
		plc_16BitBuf[index + 1]=u32data.data1[1]; 
		plc_16BitBuf[index + 2]=u32data1.data1[0]; 
		plc_16BitBuf[index + 3]=u32data1.data1[1];	
	}
	else
  {		
		PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
	}
}

static void DFLT(void)	                 //ÕûÊý×ª¸¡µã
{  	
	signed int temp1;
	if(PLC_ACC_BIT&0X01)
	{
		temp1=cos_u32_value();
		trade1=(float)temp1;					
		float_target();
	}
	else PLC_Addr+=8;              //Ìø¹ý8²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void DESQR(void)
// ¹¦ÄÜÃèÊö£º ¸¡µã¶þ½øÖÆ»»ÕûÊý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DINT(void)
{
	if(PLC_ACC_BIT&0X01)
	{
		trade=(u32)float_value();
		D_target();
	} 
	else PLC_Addr+=8;              //Ìø¹ý8²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void INT(void)
// ¹¦ÄÜÃèÊö£º ¸¡µã¶þ½øÖÆ»»ÕûÊý
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void INT(void)
{
	if(PLC_ACC_BIT&0X01)
	{
		trade=(u16)float_value();
		PLC_Addr-=2; 
		target();
	} 
	else PLC_Addr+=4;              //Ìø¹ý4²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void FLT(void)
// ¹¦ÄÜÃèÊö£º ÕûÊý×ª¸¡µã FLT
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void FLT(void)	                
{  	
	if(PLC_ACC_BIT&0X01)
	{
		trade1=(float)cos_value();			
		float_target();PLC_Addr-=2; 
	}
	else PLC_Addr+=4;              //Ìø¹ý4²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ:  static void DTAN(void)
// ¹¦ÄÜÃèÊö£º ¸¡µãÕýÇÐ DTAN
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DTAN(void)
{
	if(PLC_ACC_BIT&0X01)
	{
		trade1=(float)tan((double)float_value());
		float_target();
	} 
	else PLC_Addr+=8;              //Ìø¹ý8²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void DCOS(void)
// ¹¦ÄÜÃèÊö£º ¸¡µãÕýÓà DCOS
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  
 
//=======================================================================================================
static void DCOS(void)
{
	if(PLC_ACC_BIT&0X01)
	{
		trade1=(float)cos((double)float_value());
		float_target();
	} 
	else PLC_Addr+=8;              //Ìø¹ý8²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ:  static void DSIN(void)
// ¹¦ÄÜÃèÊö£º ¸¡µãÕýÏÒ  DSIN
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DSIN(void)
{
	if(PLC_ACC_BIT&0X01)
	{
		trade1=(float)sin((double)float_value());
		float_target();
	} 
	else PLC_Addr+=8;              //Ìø¹ý8²½³ÌÐò
}
//======================================================================================================
// º¯ÊýÃû³Æ:  static void DESQR(void)
// ¹¦ÄÜÃèÊö£º ¸¡µã¿ª·½¼ÆËã DESQR
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DESQR(void)
{
	if(PLC_ACC_BIT&0X01)
	{
		trade1=(float)sqrt((double)float_value());
		float_target();
	} 
	else PLC_Addr+=8;              //Ìø¹ý8²½³ÌÐò
}

//======================================================================================================
// º¯ÊýÃû³Æ:  static void DEADD(void)	
// ¹¦ÄÜÃèÊö£º ¸¡µã¼Ó·¨ÔËËã Ö¸ÁîDEADD
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DEADD(void)	 
{  
	if(PLC_ACC_BIT&0X01)
	{
		trade1=float_value()+ float_value(); 						
		float_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}


static void DESUB(void)	           //¸¡µã¼õ·¨ÔËËã 
{  
	float temp1,temp2;
	if(PLC_ACC_BIT&0X01)
	{
		temp1 = float_value();              
		temp2 = float_value(); 
		
		trade1=temp1-temp2;					
		float_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}



static void DEDIV(void)	           //¸¡µã³ý·¨ÔËËã 
{  
	float temp1,temp2;
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		temp1 = float_value();              
		temp2 = float_value(); 
		
		trade1=temp1/temp2;					
		float_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

static void DEMUL(void)	                //¸¡µã³Ë·¨ÔËËã
{  
	if((PLC_ACC_BIT&0X01)==0X01)
	{
		trade1=float_value()*float_value();					
		float_target();
	}
	else PLC_Addr+=12;              //Ìø¹ý12²½³ÌÐò
}

// ´«ÈË¼Ç£¬2018Äê07ÔÂ09ÈÕÐÂÔö
static void SPD(void)	              
{  
	u16 parm1 = ((*(PLC_Addr + 1)) <<8) | (u8)(*PLC_Addr) ; // ²ÎÊý1(S1.):X1»òÕßX4	 
	if((PLC_ACC_BIT&0X01)==0X01)
	{		
		  spd_t * pSpd =NULL;//È«¾Ö´¦Àí½á¹¹Ìå		
			if(parm1 == 0x401){// X1
					pSpd=&S_spd[0];
			}
			else if(parm1 == 0x404){//X4
					pSpd=&S_spd[1];			 
			}
			else{
					return;
			}
		
			if(pSpd->used == 0)
			{
				  PLC_Addr +=2;		
					pSpd->s2 =cos_value(); // ²ÎÊý2(S.)£ºÊ±¼ä
					pSpd->d =PLC_Addr; // ²ÎÊý3(D.)£º±£´æÂö³åÃÜ¶ÈÊý¾ÝµÄÆðÊ¼×ÖÈíÔª¼þµÄµØÖ·
			}
			
			/* ¶¨Ê±Æ÷³õÊ¼»¯ */
		  if(parm1 == 0x401){// X1
					if(S_spd[0].used==0)
					{
						Encoder_A0_Configuration();
						S_spd[0].used =1;
					}
			}
			else if(parm1 == 0x404){//X4
					if(S_spd[1].used==0)
					{
						Encoder_A1_Configuration();
						S_spd[1].used =1;
					}
			}
				
			if (pSpd->used != 0) 
			{		
				if(pSpd->used == 1) 
				{// Âö³åµ±Ç°¸öÊý£¬Ê£Óà²âÁ¿Ê±¼ä		
						PLC_Addr = pSpd->d;
						if(Transfer_bit1==1)
							Transfer =1 *16;                  
						else 
							Transfer =1 *2;
						
						pSpd->cn = pSpd->totalN - pSpd->lastN; //D.+1 Âö³åµ±Ç°¸öÊý
					  trade = pSpd->cn;
  					target(); // ´¦Àí×ª»»ºóÊýÖµ		
						
					  PLC_Addr -=2;		
						if(Transfer_bit1==1)
							Transfer =2 *16;                  
						else 
							Transfer =2 *2;

						trade = pSpd->s2 - pSpd->t; //D.+2 Ê£Óà²âÁ¿Ê±¼ä
						target(); // ´¦Àí×ª»»ºóÊýÖµ		
				}
				else if (pSpd->used ==2)
				{// ÒÑµ½Éè¶¨Ê±¼ä
					  pSpd->used =1;
					  Transfer =0;
						PLC_Addr = pSpd->d;						
						trade = pSpd->n; //D. ²â¶¨Öµ£ºÂö³åÊý
						target(); // ´¦Àí×ª»»ºóÊýÖµ		
				}
			}
	}
	else 
	{
		  if(parm1 == 0x401){// X1
					if(S_spd[0].used != 0) 
					{
							Encoder_A0_Restore();
						  memset((u8*)&S_spd[0],0,sizeof(spd_t));
					}
			}
			else if(parm1 == 0x404){//X4
					if(S_spd[1].used !=0) 
					{
							Encoder_A1_Restore();
						  memset((u8*)&S_spd[1],0,sizeof(spd_t));
					}	
			}			
  		PLC_Addr+=6;
	}        
}
// ´«ÈË¼Ç£¬20170512ÐÂÔö£¬´ýµ÷ÊÔ
// ·¶Î§¼ì²éÃ»×ö 
//void FNC_DRVI_Func(void) 
//{

//	u16 Temp1,Temp2;
//	s32 Temp3;
//	pulse_Pro *pPulse_Pro=NULL;//È«¾Ö´¦Àí½á¹¹Ìå
//	Temp1= PLC_ProgAddReturn(PLC_PC+8);
//  Temp2= PLC_ProgAddReturn(PLC_PC+12);
//  PLC_BIT_OFF(M8029);
//	if(Temp1==0x500)
//	 {
//			pPulse_Pro=&Gpulse_Pro[0];
//			pPulse_Pro->Gpio_pin=Temp1;
//		  pPulse_Pro->Gpio_pin2=Temp2;//×¨ÃÅÎªDIRV×öµÄ·½Ïò½Ç
//	 }else if(Temp1==0x501){
//			pPulse_Pro=&Gpulse_Pro[1];
//			pPulse_Pro->Gpio_pin=Temp1;				
//      pPulse_Pro->Gpio_pin2=Temp2;		 
//	 }else{
//		 //error
//	 }
//	 //×î´ó100k 
//  if(PLC_ACC_BIT&0x01)
//	{
//		  if(pPulse_Pro->used==0)
//			{
//				 if(PLC_FNC_P_BIT_TEST(PLC_PC-PLC_PROG_START_ADD2)==0)
//					{ 	
//					   	PLC_FNC_P_BIT_ON(PLC_PC-PLC_PROG_START_ADD2);	
//							//pPulse_Pro->mode=ePTR_MODE;
//							pPulse_Pro->Place=PLC_PC;
//							pPulse_Pro->PLSR_MaxFreq=PLC_ByteRead16(PLC_PC+4); //frequency 
//							if(pPulse_Pro->PLSR_MaxFreq>=10000)
//							{
//									M8149=1;
//							}else{
//									M8149=0;
//							}
//							M8029=0;
//							//pPulse_Pro->PWM_Width=PLC_ByteRead16(PLC_PC);	//unused  in plsy mode 
//							pPulse_Pro->CurPto=0;
//							pPulse_Pro->mode=ePTR_MODE;
//							Temp3=(s32)PLC_ByteRead16(PLC_PC);
//							if(Temp3>=0)
//							{
//                PLC_BIT_ON(ppp&0x0FFF); 
//                pPulse_Pro->TargetPto=Temp3;							
//              }else{
//                PLC_BIT_OFF(ppp&0x0FFF);
//                pPulse_Pro->TargetPto=-Temp3;							
//              }

//					//		pPulse_Pro->TargetPto=PLC_ByteRead32(PLC_PC);//pulse count 
//							pPulse_Pro->used=1;													
//						  pPulse_Pro->Ptr_Raise_time=D8148;//max Time is  5000ms   ms Îªµ¥Î»
//			    	  PTO_Plc_Plan_Pro(pPulse_Pro);		
//							/*Ó²¼þÏà¹ØµÄ³õÊ¼»¯*/
//							//PLSY_Plc_Pro(pPulse_Pro,ENABLE);
//					}				
//			}else{	
//        /*plsy is Running Just Go! Do nothing£¡*/
//      }
//		
//	}
// else 
//	{
//		PLC_FNC_P_BIT_OFF(PLC_PC-PLC_PROG_START_ADD2);	
//		 if(pPulse_Pro->used==1)
//		 {
//       if(pPulse_Pro->Place==PLC_PC) //ÄÄ¸ö¿ªÆô ÄÄ¸ö¹Ø±Õ
//			 {
//           //ÕýÕæµÄ¹Ø±Õ²ÅÐÐ
//			    	 pPulse_Pro->used=0;
//				   //Close plsy Output  Hard releated  
//				     PLSY_Plc_Pro(pPulse_Pro,DISABLE);
//				     memset((u8*)pPulse_Pro,0,sizeof(pulse_Pro));				 
//       }
//     }
//	//	PLC_PWM_STOP(PLC_ProgAddReturn(PLC_PC+8));
//	}
// PLC_PC+=16;
//}

//void FNC_D_DRVI_Func(void)
//{
//	u16 Temp1,Temp2;
//	s32 Temp3;
//	pulse_Pro *pPulse_Pro=NULL;//È«¾Ö´¦Àí½á¹¹Ìå
//	Temp1= PLC_ProgAddReturn(PLC_PC+16);
//  Temp2= PLC_ProgAddReturn(PLC_PC+20);
//  PLC_BIT_OFF(M8029);
//	if(Temp1==0x500)
//	 {
//			pPulse_Pro=&Gpulse_Pro[0];
//			pPulse_Pro->Gpio_pin=Temp1;
//		  pPulse_Pro->Gpio_pin2=Temp2;//×¨ÃÅÎªDIRV×öµÄ·½Ïò½Ç
//	 }else if(Temp1==0x501){
//			pPulse_Pro=&Gpulse_Pro[1];
//			pPulse_Pro->Gpio_pin=Temp1;				
//      pPulse_Pro->Gpio_pin2=Temp2;		 
//	 }else{
//		 //error
//	 }
//	 //×î´ó100k 
//  if(PLC_ACC_BIT&0x01)
//	{
//		  if(pPulse_Pro->used==0)
//			{
//				 if(PLC_FNC_P_BIT_TEST(PLC_PC-PLC_PROG_START_ADD2)==0)
//					{ 	
//					   	PLC_FNC_P_BIT_ON(PLC_PC-PLC_PROG_START_ADD2);	
//							//pPulse_Pro->mode=ePTR_MODE;
//							pPulse_Pro->Place=PLC_PC;
//							pPulse_Pro->PLSR_MaxFreq=PLC_ByteRead32(PLC_PC+8); //frequency 
//							if(pPulse_Pro->PLSR_MaxFreq>=10000)
//							{
//									M8149=1;
//							}else{
//									M8149=0;
//							}
//							M8029=0;
//							//pPulse_Pro->PWM_Width=PLC_ByteRead16(PLC_PC);	//unused  in plsy mode 
//							pPulse_Pro->CurPto=0;
//							pPulse_Pro->mode=ePTR_MODE;
//							Temp3=(s32)PLC_ByteRead32(PLC_PC);
//							if(Temp3>=0)
//							{
//                PLC_BIT_ON(ppp&0x0FFF); 
//                pPulse_Pro->TargetPto=Temp3;							
//              }else{
//                PLC_BIT_OFF(ppp&0x0FFF);
//                pPulse_Pro->TargetPto=-Temp3;							
//              }

//							
//							
//					//		pPulse_Pro->TargetPto=PLC_ByteRead32(PLC_PC);//pulse count 
//							pPulse_Pro->used=1;													
//						  pPulse_Pro->Ptr_Raise_time=D8148;//max Time is  5000ms   ms Îªµ¥Î»
//			    	  PTO_Plc_Plan_Pro(pPulse_Pro);		
//							/*Ó²¼þÏà¹ØµÄ³õÊ¼»¯*/
//							//PLSY_Plc_Pro(pPulse_Pro,ENABLE);
//					}				
//			}else{	
//        /*plsy is Running Just Go! Do nothing£¡*/
//      }
//		
//	}
// else 
//	{
//		PLC_FNC_P_BIT_OFF(PLC_PC-PLC_PROG_START_ADD2);	
//		 if(pPulse_Pro->used==1)
//		 {
//       if(pPulse_Pro->Place==PLC_PC) //ÄÄ¸ö¿ªÆô ÄÄ¸ö¹Ø±Õ
//			 {
//           //ÕýÕæµÄ¹Ø±Õ²ÅÐÐ
//			    	 pPulse_Pro->used=0;
//				   //Close plsy Output  Hard releated  
//				     PLSY_Plc_Pro(pPulse_Pro,DISABLE);
//				     memset((u8*)pPulse_Pro,0,sizeof(pulse_Pro));				 
//       }
//     }
//	//	PLC_PWM_STOP(PLC_ProgAddReturn(PLC_PC+8));
//	}
// PLC_PC+=24;
//}

//void FNC_P_DRVI_Func(void)
//{
////NULL  
//}

//void FNC_ZRN_Func(void)
//{
//	//×¢²áÒ»¸ö½á¹¹Ìå½øÐÐ¼´¿É
//	//Õâ¸öÓ¦¸ÃÃ»Ê²Ã´ÄÑ¶È 
//	//±à³Ì×¢Òâ·ÖÀëË¼Ïë ÕâÑùÎÊÌâºÃ½â¾ö
//}

//void FNC_D_ZRN_Func(void)
//{
////NULL  
//}


/*PLSY ÆµÂÊ£¨²ÎÊý1£©  Âö³åÊýÁ¿£¨²ÎÊý2£©  Âö³åÊä³ö£¨²ÎÊý3£ºY0/Y1£© */
void PLSY(void)
{  
#if PWM_OUTPUT_FUNC
	
		pulse_Pro *pPulse_Pro=NULL;//È«¾Ö´¦Àí½á¹¹Ìå		
	  u16 parm3 = ((*(PLC_Addr + 5)) <<8) | (u8)(*(PLC_Addr + 4)) ; // ²ÎÊý3:Y0»òÕßY1	 
	
//		PLC_BIT_OFF(M8029);	  
		if(parm3 == 0x500){// Y0
				pPulse_Pro=&gPulse_Pro[0];
				pPulse_Pro->Gpio_pin= parm3;
		}
		else if(parm3 == 0x501){//Y1
				pPulse_Pro=&gPulse_Pro[1];
				pPulse_Pro->Gpio_pin= parm3;				 
		}
		else{
        return;
		}
		//×î´ó100k 
		if(PLC_ACC_BIT&0x01)
		{
			  if(pPulse_Pro->used != 3) // Îª3Ê±¼ÆÊýÍê³É
			  {					
					pPulse_Pro->PWM_Cycle = cos_value(); // Âö³åÆµÂÊ
					pPulse_Pro->TargetPto = cos_value(); // Ö¸¶¨·¢³öÂö³åÊý
					pPulse_Pro->Place = parm3; // Êä³öµØÖ·

          /* 503ÐÞ¸´£¬ÆµÂÊ·¢Éú±ä»¯Á¢¼´¸üÐÂ */					
					if( (pPulse_Pro->used==0) 
						  || (pPulse_Pro->Last_PWM_Cycle != pPulse_Pro->PWM_Cycle) )
					{			
              pPulse_Pro->used=1;						
						  pPulse_Pro->Last_PWM_Cycle = pPulse_Pro->PWM_Cycle; // ¼ÇÂ¼µ±Ç°ÆµÂÊ
						
//							if(PLC_BIT_TEST(pPulse_Pro->Place)==0)
							{ 	
								PLC_BIT_ON(pPulse_Pro->Place);	// YnÖÃ1
								pPulse_Pro->mode=ePTY_MODE;

								if(pPulse_Pro->PWM_Cycle>=32767)
										PLC_BIT_ON(M8149); // Í£Ö¹Âö³åÊä³ö
								else
										PLC_BIT_OFF(M8149);
								PLC_BIT_OFF(M8029);

								pPulse_Pro->CurPto=0;
								pPulse_Pro->mode = ePTY_MODE;


								/*Ó²¼þÏà¹ØµÄ³õÊ¼»¯*/
								PLSY_Plc_Pro(pPulse_Pro,ENABLE);
							}				
					}
					else
					{	
					/*plsy is Running Just Go! Do nothing£¡*/
					}
			  }
				else // ´«ÈË¼Ç£¬20171230ÐÞ¸Ä
				{
				   PLC_Addr +=4; // Ìø¹ý4²½³ÌÐò
				}
		}
		else 
		{
			  PLC_Addr +=4; // Ìø¹ý4²½³ÌÐò
				if(pPulse_Pro->used)
				{
						if(pPulse_Pro->Place == parm3) //ÄÄ¸ö¿ªÆô ÄÄ¸ö¹Ø±Õ
						{
								PLC_BIT_OFF(parm3);	// ¹Ø±ÕYn
								 pPulse_Pro->used=0;
								//Close plsy Output  Hard releated  
								PLSY_Plc_Pro(pPulse_Pro,DISABLE);		
								memset((u8*)pPulse_Pro,0,sizeof(pulse_Pro));		
						}
				}
		}
		PLC_Addr+=1; // +2 ???
#endif
}


// ´«ÈË¼Ç£¬20180503ÐÂÔö
void DPLSY(void)
{
#if PWM_OUTPUT_FUNC
	pulse_Pro *pPulse_Pro=NULL;//È«¾Ö´¦Àí½á¹¹Ìå
	
	// ÐèÒªÐÞ¸ÄPLC_Addr=1byte
  u16 parm3 = ((*(PLC_Addr + 9)) <<8) | (u8)(*(PLC_Addr + 8)) ; // ²ÎÊý3:Y0»òÕßY1	 
	
	if(parm3==0x500){
			pPulse_Pro=&gPulse_Pro[0];
			pPulse_Pro->Gpio_pin=parm3;
	 }
	 else if(parm3==0x501){
			pPulse_Pro=&gPulse_Pro[1];
			pPulse_Pro->Gpio_pin=parm3;				 
	 }
	 else{
      return;
	 }
	 //×î´ó100k 
  if(PLC_ACC_BIT&0x01)
	{
			  if(pPulse_Pro->used != 3) // Îª3Ê±¼ÆÊýÍê³É
			  {					
					pPulse_Pro->PWM_Cycle = cos_u32_value(); // Âö³åÆµÂÊ
					pPulse_Pro->TargetPto = cos_u32_value(); // Ö¸¶¨·¢³öÂö³åÊý
					pPulse_Pro->Place = parm3; // Êä³öµØÖ·

          /* 503ÐÞ¸´£¬ÆµÂÊ·¢Éú±ä»¯Á¢¼´¸üÐÂ */					
					if( (pPulse_Pro->used==0) 
						  || (pPulse_Pro->Last_PWM_Cycle != pPulse_Pro->PWM_Cycle) )
					{			
              pPulse_Pro->used=1;						
						  pPulse_Pro->Last_PWM_Cycle = pPulse_Pro->PWM_Cycle; // ¼ÇÂ¼µ±Ç°ÆµÂÊ
						
							if(PLC_BIT_TEST(pPulse_Pro->Place)==0)
							{ 	
								PLC_BIT_ON(pPulse_Pro->Place);	// YnÖÃ1
								pPulse_Pro->mode=ePTY_MODE;

								if(pPulse_Pro->PWM_Cycle >= 200000)
										PLC_BIT_ON(M8149); // Í£Ö¹Âö³åÊä³ö
								else
										PLC_BIT_OFF(M8149);
								PLC_BIT_OFF(M8029);

								pPulse_Pro->CurPto=0;
								pPulse_Pro->mode = ePTY_MODE;


								/*Ó²¼þÏà¹ØµÄ³õÊ¼»¯*/
								PLSY_Plc_Pro(pPulse_Pro,ENABLE);
							}				
					}
					else
					{	
					/*plsy is Running Just Go! Do nothing£¡*/
					}
			  }
				else // ´«ÈË¼Ç£¬20171230ÐÞ¸Ä
				{
				   PLC_Addr +=8; // Ìø¹ý4²½³ÌÐò
				}
	}
 else 
	{
			  PLC_Addr +=8; // Ìø¹ý4²½³ÌÐò
				if(pPulse_Pro->used)
				{
						if(pPulse_Pro->Place == parm3) //ÄÄ¸ö¿ªÆô ÄÄ¸ö¹Ø±Õ
						{
								PLC_BIT_OFF(parm3);	// ¹Ø±ÕYn
								 pPulse_Pro->used=0;
								//Close plsy Output  Hard releated  
								PLSY_Plc_Pro(pPulse_Pro,DISABLE);		
								memset((u8*)pPulse_Pro,0,sizeof(pulse_Pro));		
						}
				}
	}							
	PLC_Addr+=2;
#endif
}

/* PWM Âö¿í£¨²ÎÊý1£© ÖÜÆÚ£¨²ÎÊý2£© Âö³åÊä³ö£¨²ÎÊý3£ºY0/Y1£©*/
 static void PWM(void)
 {
#if PWM_OUTPUT_FUNC
	
		u16 PWM_Cycle =0,PWM_Width=0;	 
		pulse_Pro *pPulse_Pro=NULL;//È«¾Ö´¦Àí½á¹¹Ìå
	 
	  u16 parm3 = ((*(PLC_Addr + 5)) <<8) | (u8)(*(PLC_Addr + 4)) ; // ²ÎÊý3:Y0»òÕßY1	 
	 
		if(parm3 == 0x500)
		{
				pPulse_Pro=&gPulse_Pro[0];
				pPulse_Pro->Gpio_pin=parm3;
		}
		else if(parm3 == 0x501)
	  {
				pPulse_Pro=&gPulse_Pro[1];
				pPulse_Pro->Gpio_pin=parm3;				 
		}
		else
	  {
        return;
		}
		//×î´ó100k 
		if(PLC_ACC_BIT&0x01)
		{ 
				PWM_Width = cos_value(); // Ö¸¶¨Âö¿í(0~32767ms)
		    PWM_Cycle = cos_value(); // ÖÜÆÚ(1~32767ms)
			
			  // ²ÎÊýÅÐ¶Ï
			  if((32767 < PWM_Width) || (32767 < PWM_Cycle)||(PWM_Cycle < PWM_Width)) // ²ÎÊýÉèÖÃÓÐÎÊÌâ
					return;
			
			 	pPulse_Pro->Place = parm3; // Êä³öµØÖ· Y0»òÕßY1
			
				if(pPulse_Pro->used==0)
				{
						pPulse_Pro->mode = ePWM_MODE;					
					
						pPulse_Pro->PWM_Width = PWM_Width; // Âö¿í
						pPulse_Pro->PWM_Cycle = PWM_Cycle; // ÖÜÆÚ

						pPulse_Pro->used=1;
						/*Ó²¼þÏà¹ØµÄ³õÊ¼»¯*/
						PWM_Plc_Pro(pPulse_Pro,ENABLE);				
				}
				else
			  {	
					  /* ÔËÐÐ¹ý³ÌÖÐ¸Ä±äÖÜÆÚºÍÂö¿í*/
						if((PWM_Cycle!=pPulse_Pro->PWM_Cycle)||(PWM_Width!=pPulse_Pro->PWM_Width))
						{
							 pPulse_Pro->PWM_Cycle=PWM_Cycle;
							 pPulse_Pro->PWM_Width=PWM_Width;
							 PWM_Plc_Pro(pPulse_Pro,ENABLE);	
						}
						/*Pwm is Running Just Go! Do nothing£¡*/
				}
		}
		else 
		{
			  PLC_Addr +=4; // Ìø¹ý4²½³ÌÐò
				if(pPulse_Pro->used)
				{
						if(pPulse_Pro->Place == parm3) //ÄÄ¸ö¿ªÆô ÄÄ¸ö¹Ø±Õ
						{
								pPulse_Pro->used=0;
								//Close Pwm Output  Hard releated  
								PWM_Plc_Pro(pPulse_Pro,DISABLE);	
								memset((u8*)pPulse_Pro,0,sizeof(pulse_Pro));						 
						}
				}
		}
		PLC_Addr+=1;	 
#endif
 }

 

static void Damount(void)	 //32Î»µÈÓÚ±È½ÏÖ¸Áî
{  
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	
	if((PLC_STL_Status ==1)||(MC.MC_Flg ==1)) 
	{
			if(PLC_STL_Status == 1)  //ÎªSTL×´Ì¬Çø
			{ 
				PLC_ACC_BIT<<=1;		
				if((temp1==temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))      
				   PLC_ACC_BIT|=1;
			}
			
#if DEBUG
#warning "ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif			
		  if (MC.MC_Flg == 1)
		  {
				if((temp1==temp2)&&(MC.PLC_MC_BIT & 0x01))					
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);
		  }	
  }
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1==temp2)     //µ±Ç°ÖµÅÐ¶Ï
		PLC_ACC_BIT|=1;
	}
}

static void amount(void)	 //16Î»µÈÓÚ±È½ÏÖ¸Áî
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
  if((PLC_STL_Status ==1)||(MC.MC_Flg ==1)) 
	{
			if(PLC_STL_Status == 1) // ÎªSTL×´Ì¬Çø
			{  
				PLC_ACC_BIT<<=1;		
				if((temp1==temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))     
						PLC_ACC_BIT|=1;				
			}
#if DEBUG
#warning "ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
		  if (MC.MC_Flg == 1)
		  {
				if((temp1==temp2)&&(MC.PLC_MC_BIT & 0x01))
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);
		  }			
  }
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1==temp2) // µ±Ç°ÖµÅÐ¶Ï
			PLC_ACC_BIT|=1;
	}
}

static void amount_OR()
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1==temp2)||(PLC_ACC_BIT&0X01))  //µ±Ç°ÖµÅÐ¶Ï
			PLC_ACC_BIT|=0X01;
	else
			PLC_ACC_BIT&=0xFE; 
}

static void Damount_OR()
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1==temp2)||(PLC_ACC_BIT&0X01))  //µ±Ç°ÖµÅÐ¶Ï
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Damount_and(void)	 //32Î»ANDµÈÓÚ±È½Ï
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1==temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void amount_and(void)	 //16Î»ANDµÈÓÚ±È½Ï
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1==temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void Dbig(void)		    //32Î»´óÓÚ±È½ÏÖ¸Áî
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	
	if((PLC_STL_Status == 1)||(MC.MC_Flg ==1))
	{
			if(PLC_STL_Status == 1)                       //ÎªSTL×´Ì¬Çø
			{  
				PLC_ACC_BIT<<=1;		
				if((temp1>temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))    
				PLC_ACC_BIT|=1;
			}
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
			if(MC.MC_Flg ==1)
			{			
				 if((temp1>temp2)&&(MC.PLC_MC_BIT & 0x01))      
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);
			}			
			
  }
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1>temp2) 						               //µ±Ç°ÖµÅÐ¶Ï
		PLC_ACC_BIT|=1;
	}
}

static void big(void)	// 16Î»´óÓÚ±È½ÏÖ¸Áî
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	
	if((PLC_STL_Status == 1)||(MC.MC_Flg ==1))
	{
			if(PLC_STL_Status == 1) // ÎªSTL×´Ì¬Çø
			{  
				PLC_ACC_BIT<<=1;		
				if((temp1>temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))      
				PLC_ACC_BIT|=1;
			}
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif			
			if(MC.MC_Flg ==1)
			{			
				 if((temp1>temp2)&&(MC.PLC_MC_BIT & 0x01))      
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);
			}
  }
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1>temp2) //µ±Ç°ÖµÅÐ¶Ï	billnie 20180615
				PLC_ACC_BIT|=1;
	}
}

static void big_OR()
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1>temp2)||(PLC_ACC_BIT&0X01))    
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dbig_OR()
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1>=temp2)||(PLC_ACC_BIT&0X01))    
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dbig_and(void)		//32Î»AND´óÓÚ±È½ÏÖ¸Áî
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1>temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void big_and(void)		//16Î»AND´óÓÚ±È½ÏÖ¸Áî
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1>temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void Dless(void)	     //32Î»Ð¡ÓÚ±È½ÏÖ¸Áî
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((PLC_STL_Status == 1) ||(MC.MC_Flg ==1))
  {
			if(PLC_STL_Status == 1) //ÎªSTL×´Ì¬Çø
			{  
				PLC_ACC_BIT<<=1;		
				if((temp1<temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))      
						PLC_ACC_BIT|=1;
			}
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
			if(MC.MC_Flg ==1)
			{
        if((temp1<temp2)&&(MC.PLC_MC_BIT & 0x01))    					
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);
			}	
  }	
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1<temp2) // µ±Ç°ÖµÅÐ¶Ï
				PLC_ACC_BIT|=1;
	}
}

static void less(void)	     //Ð¡ÓÚ±È½Ï
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((PLC_STL_Status == 1) ||(MC.MC_Flg ==1))
  { 		
			if(PLC_STL_Status == 1) //ÎªSTL×´Ì¬Çø
			{  
				PLC_ACC_BIT<<=1;		
				if((temp1<temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))    
					 PLC_ACC_BIT|=1;
			}	
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif			
			if(MC.MC_Flg ==1)
			{
				if((temp1<temp2)&&(MC.PLC_MC_BIT & 0x01))    
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);
			}		
	}
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1<temp2) //µ±Ç°ÖµÅÐ¶Ï
		   PLC_ACC_BIT|=1;
	}
}

static void less_OR()
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1<temp2)||(PLC_ACC_BIT&0X01))    
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dless_OR()
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1<temp2)||(PLC_ACC_BIT&0X01))    
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dless_and(void)	   //32Î»ANDÐ¡ÓÚ±È½Ï
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1<temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void less_and(void)	   //16Î»ANDÐ¡ÓÚ±È½Ï
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1<temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void Dless_amount(void)	     //32Î»Ð¡ÓÚµÈÓÚ±È½ÏÖ¸Áî
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((PLC_STL_Status == 1) ||(MC.MC_Flg ==1)) 
	{
			if(PLC_STL_Status == 1)            //ÎªSTL×´Ì¬Çø
			{  
					PLC_ACC_BIT<<=1;		
					if((temp1<=temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))     
							PLC_ACC_BIT|=1;
			}	
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
			if(MC.MC_Flg ==1)
			{
					if((temp1<=temp2)&&(PLC_BIT_TEST(PLC_STL_Addr))) 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);			
			}
  }
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1<=temp2) 						    //µ±Ç°ÖµÅÐ¶Ï
				PLC_ACC_BIT|=1;
	}
}	

static void less_amount(void)	      //16Î»Ð¡ÓÚµÈÓÚ±È½ÏÖ¸Áî
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((PLC_STL_Status == 1) ||(MC.MC_Flg ==1)) 
	{
			if(PLC_STL_Status == 1)           //ÎªSTL×´Ì¬Çø
			{  
//					if(temp1<=temp2)    
				  if((temp1<=temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))     
							PLC_ACC_BIT &=0xFF;
					else	
							PLC_ACC_BIT &=0xfE;
			}
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
			if(MC.MC_Flg ==1)
			{
			    if((temp1<=temp2)&&(PLC_BIT_TEST(PLC_STL_Addr))) 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);			
			}
  }	
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1<=temp2) 						               //µ±Ç°ÖµÅÐ¶Ï
				PLC_ACC_BIT|=1;
	}
}	

static void less_amount_OR()
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1<=temp2)||(PLC_ACC_BIT&0X01))    
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dless_amount_OR()
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1<=temp2)||(PLC_ACC_BIT&0X01))    
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dless_amount_and(void)	   //32Î»ANDÐ¡ÓÚµÈÓÚ±È½Ï
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1<=temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void less_amount_and(void)	//16Î»ANDÐ¡ÓÚµÈÓÚ±È½Ï
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1<=temp2)&&(PLC_ACC_BIT&0X01)) 
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0XFE;
}

static void Dbig_amount(void)	// 32Î»´óÓÚµÈÓÚ±È½ÏÖ¸Áî
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((PLC_STL_Status == 1) ||(MC.MC_Flg ==1))
	{
			if(PLC_STL_Status == 1) //ÎªSTL×´Ì¬Çø
			{  
				PLC_ACC_BIT<<=1;		
				if((temp1>=temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))     
				PLC_ACC_BIT|=1;
			}
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif			
			if(MC.MC_Flg ==1)
		  {
				 if((temp1 >= temp2)&&(MC.PLC_MC_BIT & 0x01))    
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);			
			}	
  }
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1>=temp2) //µ±Ç°ÖµÅÐ¶Ï
		PLC_ACC_BIT|=1;
	}
}

static void big_amount(void) //16Î»´óÓÚµÈÓÚ±È½ÏÖ¸Áî
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((PLC_STL_Status == 1) ||(MC.MC_Flg ==1))
	{
			if(PLC_STL_Status == 1) //ÎªSTL×´Ì¬Çø
			{  
				PLC_ACC_BIT<<=1;		
				if((temp1>=temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))     
						PLC_ACC_BIT|=1;
			}
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif			
			if(MC.MC_Flg ==1)
		  {
				 if((temp1 >= temp2)&&(MC.PLC_MC_BIT & 0x01))    
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);			
			}	
  }
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1>=temp2) // µ±Ç°ÖµÅÐ¶Ï
				PLC_ACC_BIT|=1;
	}
}

static void big_amount_OR()
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1>=temp2)||(PLC_ACC_BIT&0X01))    
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dbig_amount_OR()
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1>=temp2)||(PLC_ACC_BIT&0X01))    
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dbig_amount_and(void)	   //32Î»AND´óÓÚµÈÓÚ±È½Ï
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1>=temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void big_amount_and(void)	   //16Î»AND´óÓÚµÈÓÚ±È½Ï
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1>=temp2)&&(PLC_ACC_BIT&0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void Dno_amount(void) // 32Î»²»µÈÓÚ±È½ÏÖ¸Áî
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	
	if((PLC_STL_Status == 1) || (MC.MC_Flg ==1)) 
	{
			if(PLC_STL_Status == 1)            //ÎªSTL×´Ì¬Çø
			{  
				PLC_ACC_BIT<<=1;		
				if((temp1 != temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))     
						PLC_ACC_BIT|=1;
			}
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
			if(MC.MC_Flg ==1)
		  {
				 if((temp1 != temp2)&&(MC.PLC_MC_BIT & 0x01))    
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);			
			}	
  }
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1!=temp2) 					 //µ±Ç°ÖµÅÐ¶Ï
		PLC_ACC_BIT|=1;
	}
}

static void no_amount(void)	 //16Î»²»µÈÓÚ±È½ÏÖ¸Áî
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	
	if((PLC_STL_Status == 1) || (MC.MC_Flg ==1)) 
	{
			if(PLC_STL_Status == 1)            //ÎªSTL×´Ì¬Çø
			{  
					PLC_ACC_BIT<<=1;		
					if((temp1!=temp2)&&(PLC_BIT_TEST(PLC_STL_Addr)))     
							PLC_ACC_BIT|=1;
			}	
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif			
			if(MC.MC_Flg ==1)
		  {
				 if((temp1 != temp2)&&(MC.PLC_MC_BIT & 0x01))    
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x01);
				 else				 
						PLC_ACC_BIT = (MC.PLC_MC_BIT & 0x00);			
			}		
  }	
	else
	{ 
		PLC_ACC_BIT<<=1;
		if(temp1!=temp2) 						               //µ±Ç°ÖµÅÐ¶Ï
				PLC_ACC_BIT|=1;
	}
}

static void no_amount_OR()
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1!=temp2)||(PLC_ACC_BIT&0X01))     
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dno_amount_OR()
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1!=temp2)||(PLC_ACC_BIT&0X01))     
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0xFE; 
}

static void Dno_amount_and(void)	   //32Î»AND²»µÈÓÚ±È½ÏÖ¸Áî
{ 
	s32 temp1,temp2;
	temp1=cos_u32_value();
	temp2=cos_u32_value();
	if((temp1!=temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}

static void no_amount_and(void)	   //16Î»AND²»µÈÓÚ±È½ÏÖ¸Áî
{ 
	signed short int temp1,temp2;
	temp1=cos_value();
	temp2=cos_value();
	if((temp1!=temp2)&&((PLC_ACC_BIT&0X01)==0X01)) 
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
}


static void LDP(void)	                        //LDP
{
	if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR))	
	{ 
		PLC_ACC_BIT<<=1;
		if(!(PLC_LD_BIT(0X2fff&*PLC_Addr)))							                    //µ±Ç°ÖµÅÐ¶Ï
		PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);		     
	} 
	else  							                                                     //ÉÏÉýÑØÅÐ¶Ï
	{ 
		if(PLC_STL_Status == 1)                                             //ÎªSTL×´Ì¬Çø
		{  
			PLC_ACC_BIT<<=1;
			if((PLC_LD_BIT(0X2fff&*PLC_Addr))&&(PLC_BIT_TEST(PLC_STL_Addr)))  //µ±Ç°ÖµÅÐ¶Ï 				              
			PLC_ACC_BIT|=0x01,PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);      //
		}	
		else
		{ 
			PLC_ACC_BIT<<=1;
			if(PLC_LD_BIT(0X2fff&*PLC_Addr))							                   //µ±Ç°ÖµÅÐ¶Ï
			PLC_ACC_BIT|=0x01,PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);      //
		}
	} 
	PLC_Addr++;	    
}

static void LDF(void)	 //LDF
{ 
	if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR))	 //ÉÏÉýÑØÅÐ¶Ï
	{  
		if(PLC_STL_Status == 1)                       //ÎªSTL×´Ì¬Çø 
		{  
			PLC_ACC_BIT<<=1;
			if((!(PLC_LD_BIT(0X2fff&*PLC_Addr)))&&(PLC_BIT_TEST(PLC_STL_Addr)))//µ±Ç°ÖµÅÐ¶Ï 				              
			PLC_ACC_BIT|=0x01,PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);
		}	
		else
		{ 
			PLC_ACC_BIT<<=1;
			if(!(PLC_LD_BIT(0X2fff&*PLC_Addr)))                     //µ±Ç°ÖµÅÐ¶Ï
			PLC_ACC_BIT|=1,PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);//
		}		         
	}
	else
	{  
		PLC_ACC_BIT<<=1,PLC_ACC_BIT&=0XFE;        //Çå³ýÊä³ö±ê×¼¿ª¹Ø
		if(PLC_LD_BIT(0X2fff&*PLC_Addr))        //µ±Ç°ÖµÅÐ¶Ï
		PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);//
	}  
	PLC_Addr++;
}

static void ANDP(void)	 //ANDP
{ 
	u8  logic;
	if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR))       //²é³öµ±Ç°²½ºÅ¶ÔÓ¦µÄÂß¼­Öµ
	{ 
		logic=0;
		if(!(PLC_LD_BIT(0X2fff&*PLC_Addr)))   					   //µ±Ç°ÖµÅÐ¶Ï
		PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);         //
	}  
	else	 							                                   //ÉÏÉýÑØÅÐ¶Ï
	{ 
		if(PLC_LD_BIT(0X2fff&*PLC_Addr))	                 //µ±Ç°ÖµÅÐ¶Ï
		logic=1,PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);  //ÉÏÉýÑØ³ÉÁ¢
		else
		logic=0;		                                         //ÉÏÉýÑØ²»³ÉÁ¢
	}
	if((PLC_ACC_BIT&0x01)&&(logic==1))
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0XFE;
	PLC_Addr++;	    
}

static void ANDF(void)	 //ANDF
{ 
	u8  logic;
	if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR))			  //ÉÏÉýÑØÅÐ¶Ï
	{ 
		if(!(PLC_LD_BIT(0X2fff&*PLC_Addr)))                //µ±Ç°ÖµÅÐ¶Ï
		logic=1,PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);  //
		else
		logic=0;		 //
	}
	else
	{
		logic=0;
		if(PLC_LD_BIT(0X2fff&*PLC_Addr))                   //µ±Ç°ÖµÅÐ¶Ï
		PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);		        //
	}  
	if((PLC_ACC_BIT&0x01)&&(logic==1))
	PLC_ACC_BIT|=0X01;
	else
	PLC_ACC_BIT&=0XFE;
	PLC_Addr++;
} 

static void ORP(void)	 //ORP
{ 
	u8  logic;
	if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR))							  
	{ 
		logic=0;                                           //
		if(!(PLC_LD_BIT(0X2fff&*PLC_Addr)))							   //µ±Ç°ÖµÅÐ¶Ï
		PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);		       //
	} 
	else                                                   //ÉÏÉýÑØÅÐ¶Ï
	{ 
		if(PLC_LD_BIT(0X2fff&*PLC_Addr))							     //µ±Ç°ÖµÅÐ¶Ï
		logic=1,PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR); //
		else
		logic=0;		 //
	}	
	
	if(((PLC_ACC_BIT&0x01)==0x01)||(logic==1))
	PLC_ACC_BIT|=0x01;
	else
	PLC_ACC_BIT&=0XFE;
	PLC_Addr++;	    
}

static void ORF(void)	 //ORF
{ 
	u8  logic;
	if(PLC_PL_BIT_TEST(PLC_Addr-PLC_LAD_START_ADDR))							                            //ÉÏÉýÑØÅÐ¶Ï
	{ 
		if(!(PLC_LD_BIT(0X2fff&*PLC_Addr)))						    //µ±Ç°ÖµÅÐ¶Ï
		logic=1,PLC_PL_BIT_OFF(PLC_Addr-PLC_LAD_START_ADDR);//
		else
		logic=0;		 //
	}
	else
	{  
		logic=0;
		if(PLC_LD_BIT(0X2fff&*PLC_Addr))							   //µ±Ç°ÖµÅÐ¶Ï
		PLC_PL_BIT_ON(PLC_Addr-PLC_LAD_START_ADDR);	//
	}  
	if(((PLC_ACC_BIT&0x01)==0x01)||(logic==1))
	PLC_ACC_BIT|=1;
	else
	PLC_ACC_BIT&=~1;
	PLC_Addr++;
}

static void CJ_EX(u8 value)  //Ö´ÐÐÌøÖ¸Áî
{ 
	PLC_Addr++;
	if((*PLC_Addr&0xff00)==0x8000)
	{PLC_Addr=PLC_P_Addr[value/2],PLC_Addr++;}//È¡µÍÎ»
}

static void CJ(void)
{ 
	if(PLC_ACC_BIT&0X01)
	{
		if((*PLC_Addr&0xff00)==0x8800) CJ_EX(*PLC_Addr); 
	}
	else PLC_Addr+=2;
}
 
static void CJP(void)	  //CJP
{ 
	if(PLC_LDP_TEST())    //ÉÏÉýÑØÅÐ¶Ï
	{if((*PLC_Addr&0xff00)==0x8800) CJ_EX(*PLC_Addr);}
	else
	PLC_Addr+=2;		      //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú
}
 
static void SRET(void)
{ 
	u8 temp;
	PLC_ACC_BIT=process[0];	    //·µ»ØÉÏÒ»¸öÂß¼­×´Ì¬Öµ
	PLC_Addr=p_save[0];	  	    //·µ»ØÉÏÒ»¸ö×Ó³ÌÐòÇ°µÄÖ´ÐÐµØÖ·
	for(temp=62;temp>0;temp--)
	{
		process[temp]=process[temp+1];    //data mov down
		p_save[temp]=p_save[temp+1]; 
	}      
}


static void P_MOV(void)
{ 
	u8 temp;
	for(temp=62;temp>0;temp--)
	{
		process[temp+1]=process[temp];    //Êý¾Ý MOV up
		p_save[temp+1]=p_save[temp]; 
	}
	process[0]=PLC_ACC_BIT;	               //±£´æÉÏÒ»¸öÂß¼­×´Ì¬Öµ
	p_save[0]=PLC_Addr;				             //±£´æÉÏÒ»¸ö×Ó³ÌÐòÇ°µÄÖ´ÐÐµØÖ·
}

static void CALL_EX(u8 value)
{ 
	PLC_Addr++;
	if((*PLC_Addr&0xff00)==0x8000)
	{P_MOV(),PLC_Addr=PLC_P_Addr[value/2];}//	ÏÈÑ¹Èë×´Ì¬¼Ä´æÆ÷£¬ÒÔ¼°Ç°Ò»¸öPÖ¸ÕëµÄµØÖ·£¬
}

#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
void Func_MC()
{
//		MC.MC_Addr = 0x0FFF & *PLC_Addr;
		MC.PLC_MC_BIT <<= 1; // MC¼Ä´æÆ÷ÔÝ´æÎ»
		MC.MC_SFR += 1;
    MC.MC_Flg = 1; // MCÔËËã±êÖ¾
		if (PLC_ACC_BIT & 0x01)
				MC.PLC_MC_BIT |= 0x01; // ÔËËãÎ»		
		PLC_Addr += 2;
}

#if DEBUG
#warning "ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
void Func_MCR()
{
//		MC.MC_Addr = 0x0FFF & *PLC_Addr;
		MC.PLC_MC_BIT >>= 1; // MC¼Ä´æÆ÷ÔÝ´æÎ»
		MC.MC_SFR -= 1;
		if (MC.MC_SFR <= 0)
		{
			 MC.MC_SFR =0;
			 MC.MC_Flg = 0;	// MCÔËËã±êÖ¾  MCRÔÚÖ¸ÁîÖÐÇå³ý		
		}		
		PLC_Addr ++;
}


static void CALL(void)
{ 
	if(PLC_ACC_BIT&0X01)
	{ 
		if((*PLC_Addr&0xff00)==0x8800) 
		{CALL_EX(*PLC_Addr);}
	}
	else PLC_Addr+=2;
}

static void CALLP(void)	  //CALLP
{ 
	if(PLC_LDP_TEST())       //ÉÏÉýÑØÅÐ¶Ï
	{if((*PLC_Addr&0xff00)==0x8800)CALL_EX(*PLC_Addr);}
	else
	PLC_Addr+=2;		        //Ìõ¼þ²»Âú×ãÖ´ÐÐÌø¹ý³ÌÐò£¬¼õÐ¡CPU¿ªÏú 
}

// ´«ÈË¼Ç,20160929ÐÂÔö
static void FOR(void)
{ 
 if((PLC_ACC_BIT&0X01)==0X01)
  { 
		if(FOR_CMD.point<6) 
			FOR_CMD.point++;             //ÅÐ¶ÏÇ¶Ì×ÊýÁ¿
	  else 
			FOR_CMD.point=0;
		FOR_CMD.count[FOR_CMD.point] =(cos_value()-1);   //´æÈëÄ¿±êÑ­»·´ÎÊý¼ÇÂ¼ÏÂÀ´
		FOR_CMD.Addr[FOR_CMD.point]=PLC_Addr;            //´æÈëÄ¿±êÆðÊ¼µØÖ·
		FOR_CMD.cycle[FOR_CMD.point]=0;                  //Çå³þµ±Ç°Ñ­»·´ÎÊý
	}
}

// 0160929ÐÂÔö
static void FOR_NEXT(void)
{ 
    if(FOR_CMD.cycle[FOR_CMD.point]<FOR_CMD.count[FOR_CMD.point])  //µ±Ç°´ÎÊýÐ¡ÓÚÄ¿±ê´ÎÊýÔò·µ»Øµ½FORµÄºóÒ»¸öµØÖ·
    { 
	    PLC_Addr=FOR_CMD.Addr[FOR_CMD.point];   //·µ»ØÉÏ¸öÆðÊ¼µØÖ·
			FOR_CMD.cycle[FOR_CMD.point]++;         //PLCÑ­»·Ò»´Î
    } 
}


void expand_SET(void)
{
  BIT_SET(0X2FFF&*PLC_Addr);PLC_Addr++;
}
	
void expand_RST(void)
{
  RST(0X2FFF&*PLC_Addr);PLC_Addr++;
}
	
void expand_OUT(void)
{
  OUT(0X2FFF&*PLC_Addr);PLC_Addr++;
}
	
void expand_LD(void)
{
  LD(0X2FFF&*PLC_Addr);PLC_Addr++;
}
	
void expand_LDI(void)
{
  LDI(0x2FFF&*PLC_Addr);PLC_Addr++;
}
	
void expand_AND(void)
{
  AND(0x2FFF&*PLC_Addr);PLC_Addr++;
}
	
void expand_ANI(void)
{
  ANI(0x2FFF&*PLC_Addr);PLC_Addr++;
}
	
void expand_OR(void)
{
  OR(0x2FFF&*PLC_Addr);PLC_Addr++;
}
	
void expand_ORI(void)
{
  ORI(0x2FFF&*PLC_Addr);PLC_Addr++;
}	


static void enable_T_K(void)
{ 
	static u16 *p_data;
	T_value =*PLC_Addr%0x100;                //¸³µÍ8Î»Öµ
	PLC_Addr++;
	T_value +=(*PLC_Addr%0x100)*0x100;       //¸³¸ß8Î»Öµ
	p_data =plc_16BitBuf+0x0900+T_number;    //Ö¸ÕëÖ¸ÏòT±È½ÏµÄÖµµØÖ·
	*p_data =T_value;                        //¸³Öµ¸øµØÖ·
	timer_enable(T_number);
	OUT(0X1600+(u8)T_number);
}

static void enable_T_D(void)
{
	plc_16BitBuf[0x0900+T_number]=plc_16BitBuf[0x1000+T_value];
	timer_enable(T_number);
	OUT(0X1600+(u8)T_number);
}

static void disable_T(void)
{
	timer_disble(T_number);
	OUT(0X1600+(u8)T_number);	 //disable T coil	
	OUT(0x0600+(u8)T_number);	 //reset T over coil
}


static void T_given_value_K(void)	
{
	if(PLC_ACC_BIT&0X01)
	{
		enable_T_K();
	}
	else
	{
		PLC_Addr++;
		disable_T(); 
	}
}
static void T_given_value_D(void)
{ 
	T_value=(*PLC_Addr%0x100)/2;
	PLC_Addr++;
	switch(*PLC_Addr/0x100) 
	{ 
		case 0x86: T_value+=(*PLC_Addr%0x100)*0x80;        break;
		case 0x88: T_value+=(*PLC_Addr%0x100)*0x80+1000;   break; 
	}
	if((PLC_ACC_BIT&0X01)==0X01)  //ÊÇ·ñÓÐÐ§
		enable_T_D();
	else
		disable_T();
}

static void operation_T(void)
{ 
	T_number=*PLC_Addr;       //½«²Ù×÷¶¨Ê±Æ÷µÄºÅÂëËÍÈë
	PLC_Addr++;				        //ÏÂÒ»¸ö¹¦ÄÜÈ¡ÊÇK¸³Öµ»¹ÊÇD¸³Öµ
	switch(*PLC_Addr/0x100) 
	{ 
		case 0x80: T_given_value_K();              break;  //½øÐÐK¸³Öµ²Ù×÷
		case 0x86: T_given_value_D();              break;  //½øÐÐD¸³Öµ²Ù×÷
	}	
}

//////////////////////////////////////////////////////////////////////////////////
// 0419ÕûÀí
static void enable_C_K(void) // ÓÃ³£ÊýK½øÐÐ¸³Öµ
{
	u16 temp_bit,*p_C_enable_coil;u32 C;
	C_value=*PLC_Addr%0x100; // ¸³µÍ8Î»Öµ
	PLC_Addr++;
	C_value+=(*PLC_Addr%0x100)*0x100; // ¸³¸ß8Î»Öµ
	if(C_number >= 200) // ÅÐ¶ÏÊÇ²»ÊÇC200ÒÔÉÏµÄ ¼Ä´æÆ÷
	{  
			PLC_Addr++;		
			/* µÃµ½CÉè¶¨Öµ */
			C_value+=(*PLC_Addr%0x100)*0x10000; //¸³µÍ8Î»Öµ
			PLC_Addr++;
			C_value+=(*PLC_Addr%0x100)*0x1000000;//¸³¸ß8Î»Öµ					
			C = RAM_C200_ADDR + (C_number - 200)*4; // C200¼°ÒÔÉÏ
		
/* 23ÐÂÔö£¬±àÂëÆ÷ */
#if ENCODE_FUNC ==1			
			if(C_number == 236)
			{
					if(S_Cap_Pulse_Pro[0].used==0)
					{
							Encoder_A0_Configuration();
						
							S_Cap_Pulse_Pro[0].mode=Signal_mode;
							//S_Cap_Pulse_Pro[0].Gpio_pin=;
							S_Cap_Pulse_Pro[0].used=1;
					}
					//	Get_A0_Count();
			}
		  else if(C_number == 239)
			{								
				 if(S_Cap_Pulse_Pro[1].used==0)
				 {
						Encoder_A1_Configuration();
					 	S_Cap_Pulse_Pro[1].mode=Signal_mode;
						//	S_Cap_Pulse_Pro[1].Gpio_pin=;
						S_Cap_Pulse_Pro[1].used=1;
				 }
					 // Get_A1_Count();
			}
		  else if(C_number == 251)
			{
					if(S_Cap_Pulse_Pro[0].used==0)
						 Encoder_AB0_Configration();
						// Get_AB0_Count();
			}
			else if(C_number == 253)
			{
				  if(S_Cap_Pulse_Pro[1].used==0)
						 Encoder_AB1_Configration();
						 // Get_AB1_Count();
			}
			else
#endif /* #if ENCODE_FUNC ==1	*/
			{
//					PLC_Addr++;		
//					/* µÃµ½CÉè¶¨Öµ */
//					C_value+=(*PLC_Addr%0x100)*0x10000; //¸³µÍ8Î»Öµ
//					PLC_Addr++;
//					C_value+=(*PLC_Addr%0x100)*0x1000000;//¸³¸ß8Î»Öµ					
//					C = RAM_C200_ADDR + (C_number - 200)*4; // C200¼°ÒÔÉÏ
					
					temp_bit=1<<(C_number%0x10);
					if(PLC_RAM32(C) < C_value) //°ÑCµ±Ç°ÖµÓëÄ¿±êÖµ½øÐÐ±È½Ï
					{
							p_C_enable_coil =plc_16BitBuf+0x0270+(C_number/0X10);
							if(!((*p_C_enable_coil&temp_bit)==temp_bit))
									PLC_RAM32(C)+=1;
					}					
//					if(PLC_RAM32(C) < C_value) // ±È½ÏÒç³öÖµ
//							PLC_BIT_OFF(0x0E00+C_number);// 0x0E00ÊÇCÒç³öÏßÈ¦µÄÆðÊ¼µØÖ·
//					else
//							PLC_BIT_ON(0x0E00+C_number);
			}
			if(PLC_RAM32(C) < C_value) // ±È½ÏÒç³öÖµ
					PLC_BIT_OFF(0x0E00+C_number);// 0x0E00ÊÇCÒç³öÏßÈ¦µÄÆðÊ¼µØÖ·
			else
					PLC_BIT_ON(0x0E00+C_number);
	}
	else
	{
		static u16 *p_data;
		p_data=plc_16BitBuf+0x0500+C_number; // Cµ±Ç°Öµ 
		
		temp_bit=1<<(C_number%0x10);
		if(*p_data < C_value)             
		{
				p_C_enable_coil=plc_16BitBuf+0x0270+(C_number/0X10);//0x0270ÊÇCÊ¹ÄÜÏßÈ¦×Ö½ÚµØÖ·
				if(!((*p_C_enable_coil&temp_bit)==temp_bit))
						*p_data+=1;
		}
		if(*p_data < C_value) //±È½ÏÒç³öÖµ
				PLC_BIT_OFF(0x0E00+C_number); // 0x0E00ÊÇCÒç³öÏßÈ¦µÄÆðÊ¼µØÖ·
		else
				PLC_BIT_ON(0x0E00+C_number);
	}
	OUT(0X2700+(u8)C_number); // 0X2700ÊÇC¸´Î»ÏßÈ¦µÄÆðÊ¼µØÖ· 
}

// 19ÐÞ¸´£¬C200ÒÔÉÏËÀ»úµÄÎÊÌâ
static void enable_C_D(void) // ÓÃ¼Ä´æÆ÷D½øÐÐ¸³Öµ
{
	static u16 *p_data;
	u16 temp_bit,*p_C_enable_coil;u32 C;
	
	C_value=plc_16BitBuf[0x1000 + C_value]; // µÃµ½CÉè¶¨Öµ
	
	if(C_number >= 200) //ÅÐ¶ÏÊÇ²»ÊÇC200ÒÔÉÏµÄ ¼Ä´æÆ÷
	{  		
			C_value +=plc_16BitBuf[0x1000+C_value+1]*0x10000;
			C = RAM_C200_ADDR + (C_number-200)*4;  
			temp_bit =1<<(C_number % 0x10);
		
/* 23ÐÂÔö£¬±àÂëÆ÷ */
#if ENCODE_FUNC ==1			
			if(C_number == 236)
			{
					if(S_Cap_Pulse_Pro[0].used==0)
					{
							Encoder_A0_Configuration();
							S_Cap_Pulse_Pro[0].mode=Signal_mode;
							//S_Cap_Pulse_Pro[0].Gpio_pin=;
							S_Cap_Pulse_Pro[0].used=1;
					}
					//	Get_A0_Count();
			}
		  else if(C_number == 239)
			{								
				 if(S_Cap_Pulse_Pro[1].used==0)
				 {
						Encoder_A1_Configuration();
					 	S_Cap_Pulse_Pro[1].mode=Signal_mode;
						//	S_Cap_Pulse_Pro[1].Gpio_pin=;
						S_Cap_Pulse_Pro[1].used=1;
				 }
					 // Get_A1_Count();
			}
		  else if(C_number == 251)
			{
					if(S_Cap_Pulse_Pro[0].used==0)
						 Encoder_AB0_Configration();
						// Get_AB0_Count();
			}
			else if(C_number == 253)
			{
				  if(S_Cap_Pulse_Pro[1].used==0)
						 Encoder_AB1_Configration();
						 // Get_AB1_Count();
			}
			else
#endif /* #if ENCODE_FUNC ==1	*/
		  {
//					C_value +=plc_16BitBuf[0x1000+C_value+1]*0x10000;//					
//					C = RAM_C200_ADDR + (C_number-200)*4;  //					
//					temp_bit =1<<(C_number % 0x10);
							
					// ´«ÈË¼Ç£¬20170419ÐÞ¸´£¬C200ÒÔÉÏËÀ»úÎÊÌâ
					if(PLC_RAM32(C) < C_value) //°ÑCµ±Ç°ÖµÓëÄ¿±êÖµ½øÐÐ±È½Ï
					{
							p_C_enable_coil=plc_16BitBuf + 0x0270 + (C_number/0X10);
							if(!((*p_C_enable_coil & temp_bit) == temp_bit))
									PLC_RAM32(C)+=1;
					}

//					if(PLC_RAM32(C) < C_value) //°ÑCµ±Ç°ÖµÓëÄ¿±êÖµ½øÐÐ±È½Ï
//					{
//							PLC_BIT_OFF(0x0E00+C_number);	// 0x0E00ÊÇCÒç³öÏßÈ¦µÄÆðÊ¼Î»µØÖ·	 
//					}
//					else
//					{
//							PLC_BIT_ON(0x0E00+C_number);
//					}		
//					PLC_Addr+=2;   
		  }
			 
			if(PLC_RAM32(C) < C_value) //°ÑCµ±Ç°ÖµÓëÄ¿±êÖµ½øÐÐ±È½Ï
					PLC_BIT_OFF(0x0E00 + C_number);	// 0x0E00ÊÇCÒç³öÏßÈ¦µÄÆðÊ¼Î»µØÖ·	 
			else
					PLC_BIT_ON(0x0E00 + C_number);	
			PLC_Addr+=2;   			
	}
	else
	{
		p_data=plc_16BitBuf+0x0500+C_number; // µ±Ç°Öµ
		temp_bit=1<<(C_number%0x10);
		if(*p_data<C_value) //°ÑCµ±Ç°ÖµÓëÄ¿±êÖµ½øÐÐ±È½Ï
		{
				p_C_enable_coil=plc_16BitBuf+0x0270+(C_number/0X10); //±È½Ïenable coil
				if(!((*p_C_enable_coil&temp_bit)==temp_bit))
					*p_data+=1;
		}
		if(*p_data<=C_value)  //±È½ÏÒç³öÖµ
		   PLC_BIT_OFF(0x0E00+C_number);// 0x0E00ÊÇCÒç³öÏßÈ¦µÄÆðÊ¼Î»µØÖ·		 
		else
		   PLC_BIT_ON(0x0E00+C_number);
	}
	OUT(0X2700 + (u8)C_number); // 0X2700ÊÇC¸´Î»ÏßÈ¦µÄÆðÊ¼Î»µØÖ· 
}
 
static void disable_C_K(void)
{	
	u32 C;static u16 *p_data;
	
	C_value=*PLC_Addr%0x100; //¸³µÍ8Î»Öµ
	PLC_Addr++;
	C_value+=(*PLC_Addr%0x100)*0x100; //¸³¸ß8Î»Öµ
	
	if(C_number>=200) //ÅÐ¶ÏÊÇ²»ÊÇC200ÒÔÉÏµÄ ¼Ä´æÆ÷
	{  
	
		/* 3ÐÂÔö£¬±àÂëÆ÷ */
#if ENCODE_FUNC ==1			
			if(C_number == 236)
			{
					if(S_Cap_Pulse_Pro[0].used==1)
					{
							Encoder_A0_Restore();
						  C236 =0;	
							S_Cap_Pulse_Pro[0].used=0;
					}
			}
		  else if(C_number == 239)
			{								
					 if(S_Cap_Pulse_Pro[1].used==1)
					 {
							Encoder_A1_Restore();
						  C239 =0;	
							S_Cap_Pulse_Pro[1].used=0;
					 }
			}
		  else if(C_number == 251)
			{
					 if(S_Cap_Pulse_Pro[0].used==1)
					 {
							 Encoder_AB0_Restore();
							 S_Cap_Pulse_Pro[0].used=0;
					 }
			}
			else if(C_number == 253)
			{
					if(S_Cap_Pulse_Pro[1].used==1)
					{
						 Encoder_AB1_Restore();
						 S_Cap_Pulse_Pro[1].used=0;
					}
			}
//			else
#endif /* #if ENCODE_FUNC ==1	*/
//      {				
					PLC_Addr++;
					C_value +=(*PLC_Addr%0x100)*0x10000; //¸³µÍ8Î»Öµ // ´«ÈË¼Ç£¬20170426ÐÞ¸´=¸ÄÎª+=
					PLC_Addr++;
					C_value +=(*PLC_Addr%0x100)*0x1000000;//¸³¸ß8Î»Öµ
					
					C= RAM_C200_ADDR + (C_number - 200) *4;  
					
					if(PLC_RAM32(C) < C_value) //°ÑCµ±Ç°ÖµÓëÄ¿±êÖµ½øÐÐ±È½Ï
						PLC_BIT_OFF(0x0E00+C_number); // 0x0E00ÊÇCÒç³öÏßÈ¦µÄÆðÊ¼Î»µØÖ·		 
					else
						PLC_BIT_ON(0x0E00+C_number);  
//	    }		
	}
	else
	{
		p_data=plc_16BitBuf+0x0500+C_number;
		if(*p_data < C_value) //±È½ÏÒç³öÖµ
			PLC_BIT_OFF(0x0E00+C_number);		 
		else
			PLC_BIT_ON(0x0E00+C_number);       
	}
	OUT(0X2700+(u8)C_number); // 0X2700ÊÇC¸´Î»ÏßÈ¦µÄÆðÊ¼Î»µØÖ· 
}

static void disable_C_D(void)	//¹Ø±Õ¼ÆÊýÆ÷C
{ 
	u32 C;static u16 *p_data;  
	if(C_number >= 200) //ÅÐ¶ÏÊÇ²»ÊÇC200ÒÔÉÏµÄ ¼Ä´æÆ÷
	{ 
/* 23ÐÂÔö£¬±àÂëÆ÷ */
#if ENCODE_FUNC ==1			
			if(C_number == 236)
			{
					if(S_Cap_Pulse_Pro[0].used==1)
					{
							Encoder_A0_Restore();
						  C236 =0;	
							S_Cap_Pulse_Pro[0].used=0;
					}
			}
		  else if(C_number == 239)
			{								
					 if(S_Cap_Pulse_Pro[1].used==1)
					 {
							Encoder_A1_Restore();
						  C239 =0;	
							S_Cap_Pulse_Pro[1].used=0;
					 }
			}
		  else if(C_number == 251)
			{
					 if(S_Cap_Pulse_Pro[0].used==1)
					 {
							 Encoder_AB0_Restore();
							 S_Cap_Pulse_Pro[0].used=0;
					 }
			}
			else if(C_number == 253)
			{
					if(S_Cap_Pulse_Pro[1].used==1)
					{
						 Encoder_AB1_Restore();
						 S_Cap_Pulse_Pro[1].used=0;
					}
			}
//			else	
#endif /* #if ENCODE_FUNC ==1	*/
//			{
					C_value=plc_16BitBuf[0x1000+C_value];
					C_value+=plc_16BitBuf[0x1000+C_value+1]*0x10000;
					
					C =RAM_C200_ADDR + (C_number - 200) *4; 
					
					if(PLC_RAM32(C) < C_value) //±È½ÏÒç³öÖµ
						PLC_BIT_OFF(0x0E00+C_number);	// 0x0E00ÊÇCÒç³öÏßÈ¦µÄÆðÊ¼Î»µØÖ·	 
					else
						PLC_BIT_ON(0x0E00+C_number);
					PLC_Addr+=2; 
//	     }		
	}
	else
	{
			C_value=plc_16BitBuf[0x1000+C_value];
			p_data=plc_16BitBuf+0x0500+C_number;
			if(*p_data<C_value)            //±È½ÏÒç³öÖµ
				PLC_BIT_OFF(0x0E00+C_number);
			else
				PLC_BIT_ON(0x0E00+C_number);
	}	
	OUT(0X2700+(u8)C_number); // 0X2700ÊÇC¸´Î»ÏßÈ¦µÄÆðÊ¼Î»µØÖ· 
}

static void C_given_value_K(void)	//³ÌÐòÖÐÒÔKÀ´Éè¶¨Öµ
{
	if((PLC_ACC_BIT&0X01)==0X01)
		enable_C_K(); //¿ªÆô¼ÆÊýÆ÷
	else
		disable_C_K(); 
}

static void C_given_value_D(void)	//³ÌÐòÖÐÒÔDÀ´Éè¶¨Öµ
{  
	C_value=(*PLC_Addr%0x100)/2;
	PLC_Addr++;
	switch(*PLC_Addr/0x100) 
	{ 
		case 0x86: C_value+=(*PLC_Addr%0x100)*0x80;        break;
		case 0x88: C_value+=(*PLC_Addr%0x100)*0x80+1000;   break; 
	}
	if(PLC_ACC_BIT&0X01) 
		enable_C_D();
	else
		disable_C_D();
}
 
static void operation_C()
{
	C_number=*PLC_Addr; //½«²Ù×÷¼ÆÊýÆ÷µÄºÅÂëËÍÈë
	PLC_Addr++;	//ÏÂÒ»¸ö¹¦ÄÜÈ¡ÊÇK¸³Öµ»¹ÊÇD¸³Öµ
	switch(*PLC_Addr/0x100) 
	{
		case 0x80: C_given_value_K();break;  //½øÐÐK¸³Öµ²Ù×÷
		case 0x86: C_given_value_D();break;  //½øÐÐD¸³Öµ²Ù×÷
	}	
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  static void ASCI(void)	 
// ¹¦ÄÜÃèÊö£º HEX×ªASCII
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void ASCI(void) // 7²½          
{  	
	 if (PLC_ACC_BIT & 0x01)
	 {
//ÔÝÎ´ÊµÏÖ
			 PLC_Addr += 6;
	 }
	 else{
			PLC_Addr += 6;
	 }
}


// ÐÂÔö
//=======================================================================================================
// º¯ÊýÃû³Æ:  static void HEX(void)	 
// ¹¦ÄÜÃèÊö£º ASCII×ªHEX
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void HEX(void)	                 
{  	
	 if (PLC_ACC_BIT & 0x01)
	 {
// 524ÔÝÎ´ÊµÏÖ
	   PLC_Addr += 6;
	 }
	 else{
			PLC_Addr += 6;
	 }
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  DECO
// ¹¦ÄÜÃèÊö£º ÒëÂë
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void DECO()
{
		if (PLC_ACC_BIT & 0x01)
		{
				s16 sx;
				u16 nx;									
//			  sx = cos_value();  // ÒªÒëÂëµÄÊý¾Ý
//        dx = addr_value(); // ±£´æÒëÂë½á¹ûµÄÎ»»òÕß×ÖÈíÔª¼þ±àºÅ 
				PLC_Addr += 4;
        nx = cos_value(); // ±£´æÒëÂë½á¹ûµÄÈíÔª¼þµÄÎ»µãÊý£¨n=1~8£¬n=0Ê±²»´¦Àí£©
			  PLC_Addr -= 6;
			  sx =Special_cos_value(nx); // ÒªÒëÂëµÄÊý¾Ý
			  /* n=1~8£¬n=0Ê±²»´¦Àí */
			  if((1 <= nx) && (nx <=8)) 
				{
					trade = 0x0001 << (sx & DE[nx]);
					SpecialTarget(); // ±£´æÒëÂë½á¹ûµÄÎ»»òÕß×ÖÈíÔª¼þ±àºÅ 
					PLC_Addr += 2;
        }	
        else
				{					
					PLC_Addr += 4;
				}
		}
		else{
			 PLC_Addr += 6; 
		}
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  ENCO
// ¹¦ÄÜÃèÊö£º ±àÂë
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void ENCO()
{
		if (PLC_ACC_BIT & 0x01)
		{
			s16 sx;
			u16 nx;
			u8 i;
			
			PLC_Addr += 4;
			nx = cos_value();     
			PLC_Addr -= 6;
			sx =Special_cos_value(nx); // ÒªÒëÂëµÄÊý¾Ý
			/* n=1~8£¬n=0Ê±²»´¦Àí */
			if((1 <= nx) && (nx <=8)) 
			{
				for(i =0;i < 8;i++)
				{
					if(sx & (0x0001 << i))
					{
						trade = i & DE[nx];
						SpecialTarget(); // ±àÂëµÄÊý¾Ý
						break;
					}
				}
				PLC_Addr += 2; 
		  }
			else
			{
				PLC_Addr += 4; 
			}
		}
		else{
			PLC_Addr += 6;
		}	
}

//=======================================================================================================
// º¯ÊýÃû³Æ:  ENCO
// ¹¦ÄÜÃèÊö£º Æß¶ÎÂëÒëÂë
// Êä¡¡Èë:  void      
// Êä¡¡³ö:  void     
// È«¾Ö±äÁ¿:  

//=======================================================================================================
static void SEGD(void)
{
	if (PLC_ACC_BIT & 0x01)
	{
		u8 sx;		
		sx = (u8)(cos_value() & 0x000F); // µÍ4Î» 	
		trade = SEGD_LED[sx];
		target();
	}
	else
	{
		PLC_Addr += 4;
	}
}

//////////////////////////////////////////////////////////////////////////////////////

static void FNC_AppInstruct(void) 
 { 
	 switch(*PLC_Addr) 
	{
		case 0x0002: PLC_Addr++,expand_OUT();              break;  //M1535ÒÔÉÏµÄÖ¸Áî
		case 0x0003: PLC_Addr++,expand_SET();              break;  //M1535ÒÔÉÏµÄÖ¸Áî
		case 0x0004: PLC_Addr++,expand_RST();              break;  //M1535ÒÔÉÏµÄÖ¸Áî
		
		case 0x0005: PLC_Addr++,expand_OUT();              break;  
		case 0x0006: PLC_Addr++,expand_SET();              break; 
		case 0x0007: PLC_Addr++,expand_RST();              break;  
		case 0x0008: PLC_Addr++,LPS();                     break; 
		case 0x0009: PLC_Addr++,LPF();                     break;  
		
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
		case 0x000A: PLC_Addr++,Func_MC();                 break;  
		case 0x000B: PLC_Addr++,Func_MCR();                break;  
		
		case 0x000C: PLC_Addr++,RST_T_C();                 break;  //Ö´ÐÐRST C&T
		case 0x000D: PLC_Addr++,RST_D();                   break;  //Ö´ÐÐD¼Ä´æÆ÷¸´Î»
		
		case 0x0010: PLC_Addr++,CJ();                      break;  //CJ  
		case 0x1010: PLC_Addr++,CJP();                     break;  //CJP  
		case 0x0012: PLC_Addr++,CALL();                    break;  //CALL
		case 0x1012: PLC_Addr++,CALLP();                   break;  //CALLP
		case 0x0014: PLC_Addr++,SRET();                    break;  //SRET			
		case 0x001C: PLC_Addr=PLC_Addr;                    break;  //FEND
		
		
		case 0X0020: PLC_Addr++,FOR();                     break;  //´«ÈË¼Ç 20160929ÐÂÔö£¬FORÑ­»·
	  case 0X0022: PLC_Addr++,FOR_NEXT();                break;  //´«ÈË¼Ç 20160929ÐÂÔö£¬FOR_NEST Ñ­»·½áÊø
		
		case 0X0024: PLC_Addr++,CMP();                     break;  //16Î»±È½Ï´«ËÍÖ¸Áî
		case 0X1024: PLC_Addr++,CMPP();                    break;  //16Î»ÉÏÉýÑØ±È½Ï´«ËÍÖ¸Áî
		case 0X0025: PLC_Addr++,DCMP();                    break;  //32Î»±È½Ï´«ËÍÖ¸Áî
		case 0X1025: PLC_Addr++,DCMPP();                   break;  //32Î»ÉÏÉýÑØ±È½Ï´«ËÍÖ¸Áî
		case 0X0026: PLC_Addr++,ZCP();                     break;  //16Î»Çø¼äÖµ±È½Ï´«ËÍÖ¸Áî
		case 0X0027: PLC_Addr++,DZCP();                    break;  //32Î»Çø¼äÖµ±È½Ï´«ËÍÖ¸Áî
		
		// 28¶Á
		case 0x0028: PLC_Addr++,MOV();		                 break;  //Ö´ÐÐ16bit´«ËÍÖ¸Áî
		case 0X0029: PLC_Addr++,DMOV();                    break;  //DMOV 
		case 0X002A: PLC_Addr++,SMOV();                    break;  //SMOV 	
		case 0X002C: PLC_Addr++,CML();                     break;  //CMLÈ¡·´Ö¸Áî
		case 0X002D: PLC_Addr++,DCML();                    break;  //DCMLÈ¡·´Ö¸Áî
		case 0X002E: PLC_Addr++,BMOV();                    break;  //³ÉÅú´«ËÍ
		case 0X0030: PLC_Addr++,FMOV();                    break;  //¶àµã´«ËÍ
		case 0X0031: PLC_Addr++,DFMOV();                   break;  //32Î»¶àµã´«ËÍ	
		case 0X0032: PLC_Addr++,XCH();                     break;  //½»»»´«ËÍ
		case 0X0033: PLC_Addr++,DXCH();                    break;  //32Î»½»»»´«ËÍ
		case 0X0034: PLC_Addr++,BCD();                     break;  //¶þ½øÖÆ×ª»»BCD
		case 0X0035: PLC_Addr++,DBCD();                    break;  //¶þ½øÖÆ×ª»»DBCD
		case 0X0036: PLC_Addr++,BIN();                     break;  //¶þ½øÖÆ×ª»»BIN
		case 0X0037: PLC_Addr++,DBIN();                    break;  //¶þ½øÖÆ×ª»»DBIN
		
		case 0X0038: PLC_Addr++,ADD();					           break;  //¼Ó·¨Ö¸Áî
		case 0x0039: PLC_Addr++,DADD();                    break;  //DADD¼Ó·¨ÔËËã			
		case 0X003A: PLC_Addr++,SUB();					           break;  //¼õ·¨Ö¸Áî
		case 0x003B: PLC_Addr++,DSUB();                    break;  //DSUB¼õ·¨ÔËËã			
		case 0x003C: PLC_Addr++,MUL();                     break;  //MUL ³Ë·¨Ö¸Áî
		case 0x003D: PLC_Addr++,DMUL();                    break;  //DMUL³Ë·¨ÔËËã			
		case 0x003E: PLC_Addr++,DIV();                     break;  //DIV ³Ë·¨Ö¸Áî
		case 0x003F: PLC_Addr++,DDIV();                    break;  //DDIV³ý·¨ÔËËã			
		case 0x0040: PLC_Addr++,INC();                     break;  //16Î»Âß¼­ÔËËã¼Ó1Ö¸Áî
		case 0x1040: PLC_Addr++,INCP();                    break;  //16Î»ÉÏÉýÑØÂß¼­ÔËËã¼Ó1Ö¸Áî
		case 0x0041: PLC_Addr++,DINC();                    break;  //32Î»Âß¼­ÔËËã¼Ó1Ö¸Áî
		case 0x1041: PLC_Addr++,DINC_P();                  break;  //32Î»ÉÏÉýÑØÂß¼­ÔËËã¼Ó1Ö¸Áî
		case 0x0042: PLC_Addr++,DEC();                     break;  //16Î»Âß¼­ÔËËã¼õ1Ö¸Áî
		case 0x1042: PLC_Addr++,DECP();                    break;  //16Î»ÉÏÉýÑØÂß¼­ÔËËã¼õ1Ö¸Áî
		case 0x0043: PLC_Addr++,DDEC();                    break;  //32Î»Âß¼­ÔËËã¼õ1Ö¸Áî
		case 0x0044: PLC_Addr++,WAND();	                   break;  //Âß¼­ÔËËãÓëÂß¼­
		case 0x0045: PLC_Addr++,DWAND();	                 break;  //32Î»Âß¼­ÔËËãÓëÂß¼­
		case 0x0046: PLC_Addr++,WOR();                     break;  //Âß¼­ÔËËã»òÂß¼­
		case 0x0047: PLC_Addr++,DWOR();                    break;  //32Î»Âß¼­ÔËËã»òÂß¼­
		case 0x0048: PLC_Addr++,WXOR();                    break;  //Âß¼­ÔËËãÒì»òÂß¼­
		case 0x0049: PLC_Addr++,DWXOR();                   break;  //32Î»Âß¼­ÔËËãÒì»òÂß¼­
		case 0x004A: PLC_Addr++,NEG();                     break;  //Âß¼­ÔËËãÈ¡¸ºÊý
		case 0x004B: PLC_Addr++,DNEG();                    break;  //32Î»Âß¼­ÔËËãÈ¡¸ºÊý			
		
		/* Ñ­»·ÒÆÎ»Ö¸Áî */
		case 0x004C: PLC_Addr++,ROR();                     break;  //ROR
		case 0x004D: PLC_Addr++,DROR();                    break;  //DROR
		case 0x004E: PLC_Addr++,ROL();                     break;  //ROL
		case 0x004F: PLC_Addr++,DROL();                    break;  //DROL
		case 0x0050: PLC_Addr++,RCR();                     break;  //RCR
		case 0x0051: PLC_Addr++,DRCR();                    break;  //DRCR
		case 0x0052: PLC_Addr++,RCL();                     break;  //RCL
		case 0x0053: PLC_Addr++,DRCL();                    break;  //DRCL
		
		case 0x0060: PLC_Addr++,ZRST();                    break; 
		
		case 0x0062: PLC_Addr++,DECO();	                   break;  //DECO ÒëÂë£¬0423ÐÂÔö
 		case 0x0064: PLC_Addr++,ENCO();	                   break;  //ENCO ±àÂë£¬423ÐÂÔö

		case 0x006A: PLC_Addr++,MEAN();                    break;	 //MEAN£¬ÇóÆ½¾ùÖµÖ¸Áî		
		case 0x0070: PLC_Addr++,SQR();	                   break;  //SQR16Î»ÕûÊý¿ª·½			
		case 0x0071: PLC_Addr++,DSQR();	                   break;  //SQR32Î»ÕûÊý¿ª·½
		
		case 0x0072: PLC_Addr++,FLT();	                   break;  //16Î»ÕûÊý×ª¸¡µã
		case 0x0073: PLC_Addr++,DFLT();	                   break;  //32Î»ÕûÊý×ª¸¡µã	
		case 0x0076: PLC_Addr++,REFF();	                   break;  //REFF	
		case 0x0078: PLC_Addr++,MTR();	                   break;  //MTR
    case 0x007A: PLC_Addr++,HSCS();		                 break;  //¸ßËÙ¼ÆÊýÖÃÎ»  
		
		case 0x0080: PLC_Addr++,SPD();                     break;  // SPD
  	case 0x0084: PLC_Addr++,PWM();                     break;  // PWMÊä³ö
		case 0x0082: PLC_Addr++,PLSY();                    break;  // ¸ßËÙÂö³åÊä³ö
		case 0x0083: PLC_Addr++,DPLSY();                    break;  // ¸ßËÙÂö³åÊä³ö
		
		case 0x0094: PLC_Addr++,ALT();	                   break;  //ALT
		
	  case 0x00A2: PLC_Addr++,SEGD();	                   break;  //SEGD£¬

	  case 0x00AC: PLC_Addr++,FROM();	                   break;  //SEGD£¬
		case 0x00AE: PLC_Addr++,TO();	                     break;  //SEGD£¬
		// ´«ÈË¼Ç£¬20161128ÐÂÔö
		case 0x00B0: PLC_Addr++,RS();	                     break;  // RS£¬
		
	  case 0x00B4: PLC_Addr++,ASCI();	                   break;  //ASCI£¬
	  case 0x00B6: PLC_Addr++,HEX();	                   break;  //HEX£¬
		
		case 0x00C0: PLC_Addr++,PID();	                   break;  //PID
		case 0x00ED: PLC_Addr++,ECMP();	                   break;  //ECMP
		case 0x00EE: PLC_Addr++,EZCP();	                   break;  //EZCP
		
    case 0x00F1: PLC_Addr++,DEMOV();                   break;  //
// 		case 0x00FD: PLC_Addr++,DEBCD();	                 break;  //DEBCD

		case 0x0101: PLC_Addr++,DEADD();                   break;  //¸¡µã¼Ó·¨ÔËËã
		case 0x0103: PLC_Addr++,DESUB();	                 break;  //¸¡µã¼õ·¨ÔËËã
		case 0x0107: PLC_Addr++,DEDIV();	                 break;  //¸¡µã³Ë·¨ÔËËã
		case 0x0105: PLC_Addr++,DEMUL();                   break;  //¸¡µã³ý·¨ÔËËã
		case 0x010F: PLC_Addr++,DESQR();                   break;  //DESQR¸¡µã¿ª·½
		case 0x0112: PLC_Addr++,INT();                     break;  //INT
		case 0x0113: PLC_Addr++,DINT();                    break;  //DINT
		case 0x0115: PLC_Addr++,DSIN();	                   break;  //DSIN
		case 0x0117: PLC_Addr++,DCOS();	                   break;  //DCOS
		case 0x0119: PLC_Addr++,DTAN();	                   break;  //DTAN			

		
		case 0x0136: PLC_Addr++,SWAP();                    break;  //SWAP
		case 0x0137: PLC_Addr++,DSWAP();                   break;  //DSWAP
		
		case 0x0150: PLC_Addr++,TCMP();	                   break;  //TCMP
		case 0x0152: PLC_Addr++,TZCP();	                   break;  //TZCP
		case 0x0154: PLC_Addr++,TADD();	                   break;  //TADD
		case 0x0156: PLC_Addr++,TSUB();	                   break;  //TSUB		
		case 0x015C: PLC_Addr++,TRD();	                   break;  //TRD	
		case 0x015E: PLC_Addr++,TWR();	                   break;  //TWR	
		case 0x0164: PLC_Addr++,GRY();	                   break;  //GRY
		case 0x0165: PLC_Addr++,DGRY();	                   break;  //DGRY
		case 0x0166: PLC_Addr++,GBIN();	                   break;  //GBIN
		case 0x0167: PLC_Addr++,DGBIN();	                 break;  //DGBIN
		
	
		case 0x01C2: PLC_Addr++,expand_LD();               break;  //M1535ÒÔÉÏµÄÖ¸Áî
		case 0x01C3: PLC_Addr++,expand_LDI();              break;  //
		case 0x01C4: PLC_Addr++,expand_AND();              break;  //
		case 0x01C5: PLC_Addr++,expand_ANI();              break;  //
		case 0x01C6: PLC_Addr++,expand_OR();               break;  //
		case 0x01C7: PLC_Addr++,expand_ORI();              break;  //
		
		case 0x01CA: PLC_Addr++,LDP();			               break;  //ÉÏÉýÑÓ´¦Àí³ÌÐò
		case 0x01CB: PLC_Addr++,LDF();			               break;  //ÉÏÉýÑÓ´¦Àí³ÌÐò
		case 0x01CC: PLC_Addr++,ANDP();			               break;  //ÉÏÉýÑÓ´¦Àí³ÌÐò
		case 0x01CD: PLC_Addr++,ANDF();			               break;  //ÉÏÉýÑÓ´¦Àí³ÌÐò
		case 0x01CE: PLC_Addr++,ORP();			               break;  //ÉÏÉýÑÓ´¦Àí³ÌÐò
		case 0x01CF: PLC_Addr++,ORF();			               break;  //ÉÏÉýÑÓ´¦Àí³ÌÐò
		
		
		case 0X01D0: PLC_Addr++,amount();                  break;  //LD 16Î»µÈÓÚ±È½Ï
		case 0X01D1: PLC_Addr++,Damount();                 break;  //LD 32Î»µÈÓÚ±È½Ï
		case 0X01D2: PLC_Addr++,big();                     break;  //LD 16Î»´óÓÚ±È½Ï
		case 0X01D3: PLC_Addr++,Dbig();                    break;  //LD 32Î»´óÓÚ±È½Ï
		case 0X01D4: PLC_Addr++,less();                    break;  //LD 16Î»Ð¡ÓÚ±È½Ï
		case 0X01D5: PLC_Addr++,Dless();                   break;  //LD 32Î»Ð¡ÓÚ±È½Ï
		case 0X01D8: PLC_Addr++,no_amount();	             break;  //LD 16Î»²»µÈÓÚ±È½ÏÖ¸Áî
		case 0X01D9: PLC_Addr++,Dno_amount();	             break;  //LD 32Î»²»µÈÓÚ±È½ÏÖ¸Áî
		case 0X01DA: PLC_Addr++,less_amount();             break;  //LD 16Î»Ð¡ÓÚµÈÓÚ±È½Ï
		case 0X01DB: PLC_Addr++,Dless_amount();            break;  //LD 32Î»Ð¡ÓÚµÈÓÚ±È½Ï
		case 0X01DC: PLC_Addr++,big_amount();              break;  //LD 16Î»´óÓÚµÈÓÚ±È½Ï
		case 0X01DD: PLC_Addr++,Dbig_amount();             break;  //LD 32Î»´óÓÚµÈÓÚ±È½Ï
		
		case 0X01E0: PLC_Addr++,amount_and();              break;  //LD AND 16Î»µÈÓÚ±È½Ï
		case 0X01E1: PLC_Addr++,Damount_and();             break;  //LD AND 32Î»µÈÓÚ±È½Ï
		case 0X01E2: PLC_Addr++,big_and();                 break;  //LD AND 16Î»´óÓÚ±È½Ï
		case 0X01E3: PLC_Addr++,Dbig_and();                break;  //LD AND 32Î»´óÓÚ±È½Ï
		case 0X01E4: PLC_Addr++,less_and();                break;  //LD AND 16Î»Ð¡ÓÚ±È½Ï
		case 0X01E5: PLC_Addr++,Dless_and();               break;  //LD AND 32Î»Ð¡ÓÚ±È½Ï
		case 0X01E8: PLC_Addr++,no_amount_and(); 	         break;  //LD 16Î»²»µÈÓÚ±È½ÏÖ¸Áî
		case 0X01E9: PLC_Addr++,Dno_amount_and(); 	       break;  //LD 32Î»²»µÈÓÚ±È½ÏÖ¸Áî
		case 0X01EA: PLC_Addr++,less_amount_and();         break;  //LD AND 16Î»Ð¡ÓÚµÈÓÚ±È½Ï
		case 0X01EB: PLC_Addr++,Dless_amount_and();        break;  //LD AND 32Î»Ð¡ÓÚµÈÓÚ±È½Ï
		case 0X01EC: PLC_Addr++,big_amount_and();          break;  //LD AND 16Î»´óÓÚµÈÓÚ±È½Ï
		case 0X01ED: PLC_Addr++,Dbig_amount_and();         break;  //LD AND 32Î»´óÓÚµÈÓÚ±È½Ï
		
		case 0X01F0: PLC_Addr++,amount_OR();               break;  //LD OR 16Î»µÈÓÚ±È½Ï
		case 0X01F1: PLC_Addr++,Damount_OR();              break;  //LD OR 32Î»µÈÓÚ±È½Ï
		case 0X01F2: PLC_Addr++,big_OR();                  break;  //LD OR 16Î»´óÓÚ±È½Ï
		case 0X01F3: PLC_Addr++,Dbig_OR();                 break;  //LD OR 32Î»´óÓÚ±È½Ï
		case 0X01F4: PLC_Addr++,less_OR();                 break;  //LD OR 16Î»Ð¡ÓÚ±È½Ï
		case 0X01F5: PLC_Addr++,Dless_OR();                break;  //LD OR 32Î»Ð¡ÓÚ±È½Ï
		case 0X01F8: PLC_Addr++,no_amount_OR(); 	         break;  //LD 16Î»²»µÈÓÚ±È½ÏÖ¸Áî
		case 0X01F9: PLC_Addr++,Dno_amount_OR(); 	         break;  //LD 32Î»²»µÈÓÚ±È½ÏÖ¸Áî
		case 0X01FA: PLC_Addr++,less_amount_OR();          break;  //LD OR 16Î»Ð¡ÓÚµÈÓÚ±È½Ï
		case 0X01FB: PLC_Addr++,Dless_amount_OR();         break;  //LD OR 32Î»Ð¡ÓÚµÈÓÚ±È½Ï
		case 0X01FC: PLC_Addr++,big_amount_OR();           break;  //LD OR 16Î»´óÓÚµÈÓÚ±È½Ï
		case 0X01FD: PLC_Addr++,Dbig_amount_OR();          break;  //LD OR 32Î»´óÓÚµÈÓÚ±È½Ï					
		
		case 0x000F: PLC_Addr=PLC_Addr;                    break;  //Èç¹ûÓöµ½ENDÖ¸ÁîÔòÊ¹ºóÃæ½áÊø
		case 0XF7FF: PLC_Addr++,RET();                     break;  //RET
		

//		case ???: PLC_Addr++,WSFR();                 break;  //WSFR ×ÖÓÒÒÆ¶¯
//		case ???: PLC_Addr++,WSFL();                 break;  //WSFL ×Ö×óÒÆ¶¯
//		case ???: PLC_Addr++,SFWR();                 break;  //SFWR ÒÆÎ»Ð´Èë
//		case ???: PLC_Addr++,SFRD();                 break;  //SFRD ÒÆÎ»¶Á³ö

// 		case ???: PLC_Addr++,SUM();	                 break;  //SUM
// 		case ???: PLC_Addr++,BON();	                 break;  //BON

//	  case ???: PLC_Addr++,PRUN();	               break;  //PRUN
		
		default:PLC_PROG_ERROR(M8065,02); PLC_Addr++;      break;  //Óöµ½²»Ö§³ÖµÄÃüÁî
	}
}
 
void find_p(void)//²éÕÒ P ËùÔÚµÄµØÖ·
{  
	u16 temp;
	PLC_Addr=PLC_LAD_START_ADDR;
	for(temp=0;temp<15999;temp++)//×Ü¹²16000²½
	{ 
		if((*PLC_Addr&0xFF00)==0xB000)
		PLC_P_Addr[*PLC_Addr%0x100]=PLC_Addr;
		PLC_Addr++;
	}
}

void RST_Y(void)
{
	plc_16BitBuf[80]=0;
	plc_16BitBuf[81]=0;
}

u16 find_toend(void)//²éÕÒ P ËùÔÚµÄµØÖ·
{  
	u16 temp;
	PLC_Addr=PLC_LAD_START_ADDR-1;
	temp=0;	
	do{
	  PLC_Addr++; 
		temp++;
	}
	while((!(*PLC_Addr==0x000f))&&(temp<15998)); 	 
	return temp; 
}

static u8  puls,run_flag; 

// ÐÂÔö£¬PLCÔÚStop×´Ì¬ÏÂÄ¬ÈÏ³õÊ¼»¯
void PLC_StopDefaultInit(void)
{
		PLC_BIT_OFF(M8000);	                     // Ã»ÓÐÔËÐÐÇ¿ÖÆM80000ÎªOFF
		PLC_BIT_ON(M8001);	                     // Ã»ÓÐÔËÐÐÇ¿ÖÆM80001Îªon
		D8012=0; 
		edit_prog=0;	                           // ±à³ÌÊ±ÒªÓÃµ½
		puls=0; 		                             // ³õÊ¼»¯Âö³åÓÃµ½8002 8003
//		STOP_LAMP_OFF;                           // ¹Ø±ÕÔËÐÐµÆ,Èç¹û´ÓÔËÐÐ×´Ì¬ÇÐ»»µ½Í£Ö¹×´Ì¬£¬ÐèÒªÇå³ýYÊä³ö
		gCommLedFlashFlg =0; // Ãð
	  PLC_STL_CMD = 0;   		
		PLC_STL_Status = 0; 	                   // ÉÏ´Î³ÌÐòÖÐµÄ²½½ø	
	
		/* Âö³åÊä³ö */
		/* ´«ÈË¼Ç£¬20170425ÐÂÔö */
#if PWM_OUTPUT_FUNC
		PWM_Y0_Restore_Config();                  // »Ö¸´IO¿ÚµÄÉèÖÃ
		PWM_Y1_Restore_Config();
		PulseOutputInit();                        // ³õÊ¼»¯Âö³åÊä³öÈ«¾Ö½á¹¹Ìå 
#endif
		/* Âö³åÊäÈë */
#if ENCODE_FUNC
		Cap_PulseInputInit();                     // Âö³åÄ£Ê½ÉèÖÃ																		 
		X_Io_Restore();                           // ±àÂëÆ÷IOÓ²¼þ¸´Î»		
#endif

}

// 9ÓÅ»¯
void PLC_ProInstructParse(void)
{ 
  if(PLC_RUN) // ²¦¶¯¿ª¹ØÖÁRUN,ÔËÐÐ³ÌÐò
  {
		if(run_flag == 1)
		{
			 run_flag = 0;
			 PLC_RW_RAM_8BIT(0X01E0)=0x09;		 
		}
		
		if(PLC_RW_RAM_8BIT(0X01E0)==0x09)     // ÊÇ·ñÐèÒªÔËÐÐ³ÌÐò
		{
				PLC_BIT_ON(M8000);	              // ÔËÐÐÇ¿ÖÆM80000ÎªON
				PLC_BIT_OFF(M8001);	              // ÔËÐÐÇ¿ÖÆM80001Îªoff
//				RUN_LAMP_ON;                      // ÁÁÆðÔËÐÐµÆ
			
			  if(gCommLedFlashFlg!=2)
					gCommLedFlashFlg =1; // ³£ÁÁ
			
				if(edit_prog== 0)		            // ÅÐ¶ÏÊÇ·ñ´æÔÚ³ÌÐò±à¼­£¬Èç¹û±à¼­Ò»´Î³ÌÐòºó±ØÐèÖØÐÂ¼ÆËãPËùÔÚµÄÖ·
				{ 
						edit_prog=1;					
						find_p();
						if(find_toend()>15998)
						{  
							 PLC_RW_RAM_8BIT(0X01E0)=0x09;
goto all_end;  
						}
				}
				
				if(puls == 0x00)		               // ³õÊ¼»¯Âö³åÓÃµ½8002 8003
				{
						PLC_BIT_ON(M8002);
						PLC_BIT_OFF(M8003);
				}
				
				PLC_Addr =PLC_LAD_START_ADDR;       // PLCµ½ÆðÊ¼µØÖ·
				
				if(Write_Pro_flag == 0)            // ·ÇÌÝÐÎÍ¼Ð´Èë
					 PLC_IO_Refresh();               // Ë¢ÐÂYÊä³ö  
				
				do
			  {
					switch(*PLC_Addr/0x100)          // È¡¸ß8Î»µÄÊý¾Ý
					{ 
						case 0x06: operation_T(),PLC_Addr++;                    break;  //operation all timer
						case 0x0E: operation_C(),PLC_Addr++;                    break;  //
						
						/* ²Ù×÷SÎ»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x20: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x30: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x40: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x50: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x60: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x70: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  // 
						/* ²Ù×÷SÎ»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x21: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x31: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x41: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x51: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x61: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x71: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						/* ²Ù×÷SÎ»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x22: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x32: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x42: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x52: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x62: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x72: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						/* ²Ù×÷SÎ»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x23: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x33: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x43: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x53: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x63: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x73: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						/* ²Ù×÷XÎ»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x24: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x34: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x44: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x54: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x64: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x74: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						/* ²Ù×÷YÎ»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x25: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x35: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x45: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x55: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x65: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x75: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XC5: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						case 0XD5: BIT_SET(0X0FFF&*PLC_Addr),PLC_Addr++;	      break;  //
						case 0XE5: RST(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/* ²Ù×÷TÎ»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x26: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x36: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x46: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x56: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x66: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x76: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XC6: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/* ²Ù×÷TÎ»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x27: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x37: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x47: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x57: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x67: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x77: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XC7: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/* ²Ù×÷M0_255Î»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x28: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x38: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x48: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x58: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x68: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x78: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XC8: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						case 0XD8: BIT_SET(0X0FFF&*PLC_Addr),PLC_Addr++;	      break;  //
						case 0XE8: RST(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //	
						/* ²Ù×÷M256_511Î»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x29: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x39: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x49: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x59: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x69: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x79: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XC9: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						case 0XD9: BIT_SET(0X0FFF&*PLC_Addr),PLC_Addr++;	      break;  //
						case 0XE9: RST(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/* ²Ù×÷M512_767Î»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x2A: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x3A: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x4A: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x5A: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x6A: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x7A: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XCA: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						case 0XDA: BIT_SET(0X0FFF&*PLC_Addr),PLC_Addr++;	      break;  //
						case 0XEA: RST(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/* ²Ù×÷M768_1023Î»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x2B: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x3B: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x4B: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x5B: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x6B: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x7B: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XCB: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						case 0XDB: BIT_SET(0X0FFF&*PLC_Addr),PLC_Addr++;	      break;  //
						case 0XEB: RST(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/* ²Ù×÷M1024_1279Î»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x2C: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x3C: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x4C: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x5C: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x6C: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x7C: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XCC: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						case 0XDC: BIT_SET(0X0FFF&*PLC_Addr),PLC_Addr++;	      break;  //
						case 0XEC: RST(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/* ²Ù×÷M1280_1535Î»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x2D: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x3D: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x4D: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x5D: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x6D: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x7D: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XCD: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						case 0XDD: BIT_SET(0X0FFF&*PLC_Addr),PLC_Addr++;	      break;  //
						case 0XED: RST(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/* ²Ù×÷C0-C255Î»Ôª¼þËùÓÐµÄº¯Êý */
						case 0x2E: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x3E: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x4E: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x5E: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x6E: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x7E: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						/*m8000-m8255*/
						case 0x2F: LD(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x3F: LDI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0x4F: AND(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x5F: ANI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;
						case 0x6F: OR(0X0FFF&*PLC_Addr),PLC_Addr++;             break;  //
						case 0x7F: ORI(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0XCF: OUT(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						case 0XDF: BIT_SET(0X0FFF&*PLC_Addr),PLC_Addr++;	      break;  //
						case 0XEF: RST(0X0FFF&*PLC_Addr),PLC_Addr++;			      break;  //
						/**********************STL²½½øÄ£Ê½***************************/
						case 0xF0: STL(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //S
						case 0xF1: STL(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0xF2: STL(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						case 0xF3: STL(0X0FFF&*PLC_Addr),PLC_Addr++;            break;  //
						
						////////////////////////////////////////////////////////
						//»ù±¾Âß¼­Ö¸Áî¶þ£¬ÈçANB¡¢ORB¡¢MPP¡¢MRD¡¢MPS¡¢INV µÈ
						case 0XFF: 
						{
							other_function(*PLC_Addr);
							PLC_Addr++;	      
							break;   //MPP,MPS
						}
						case 0xB0: //Ö¸ÕëP±êÊ¶
						{
							PLC_Addr++;                                  
							break;  
						}
						case 0x00: //Óöµ½0X001CÎªFEND,0X000FÎªENDÖ¸Áî   
						{
							if(((*PLC_Addr%0x100)==0x1C)||((*PLC_Addr%0x100)==0x0F))
goto all_end;
						}
						
						//////////////////////////////////////////////////////////////
						// 9×¢ÊÍ£¬Ó¦ÓÃÖ¸Áî				
						//////////////////////////////////////////////////////////////					
						default: //Óöµ½²»Ö§³ÖµÄÃüÁî ,´Ë´¦ÐèÒªÖ´ÐÐÃüÁîÎª16bitµÄÖ¸Áî
						{
							FNC_AppInstruct();                           
							break; 
						}
					}
				}while(1);
				
all_end: 
					D8010=D8011=D8012=plc_scan_time;       // ±£³ÖÉ¨ÃèÊ±¼ä
					plc_scan_time=0;                       // Çå³ýÉ¨ÃèÊ±¼ä	
					puls=0x01;		 
					PLC_BIT_OFF(M8002),PLC_BIT_ON(M8003);  // ³õÊ¼»¯Âö³åÓÃµ½8002 8003
				  
#if DEBUG
#warning "Äê03ÔÂ20ÈÕÐÂÔö£¬MCºÍMCRÖ¸Áî";
#endif
					MC.PLC_MC_BIT = 0;    
					MC.MC_SFR = 0;				  
						 
		 } 
		else  // ÈíÍ£
		{ 
	      PLC_StopDefaultInit();
			
				if(Write_Pro_flag == 0)
				{
					 RST_Y(); 
					 PLC_IO_Refresh();                     // Ë¢ÐÂYÊä³ö  
					 RST_T_D_C_M_data();
				}  
				
		}
	}
	else	// ²¦¶¯¿ª¹ØÖÁSTOP	 
	{    
      PLC_StopDefaultInit();
		
			Write_Pro_flag = 0;
			RST_Y();   												 // Èç¹û´ÓÔËÐÐ×´Ì¬ÇÐ»»µ½Í£Ö¹×´Ì¬£¬ÐèÒªÇå³ýYÊä³ö 
			PLC_IO_Refresh();
		
			if(run_flag == 0)
			{
					run_flag = 1;
					plc_scan_time=0;                      
					RST_T_D_C_M_data();
			}			
	}
	plc_16BitBuf[0X701]=0X000;		          // ÉèÖÃ°æ±¾ºÅ
} 

