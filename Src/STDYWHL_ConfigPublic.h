/**
 * @file        CL42T_ConfigPublic.h
 * @brief       Driver Module for Driver CL42T.
 * @note        TemplateDetailsDescription.\n
 *
 * @author      mba
 * @date        21/01/2025
 * @version     1.0
 */
  
#ifndef STDYWHL_CONFIGPUBLIC_H_INCLUDED
#define STDYWHL_CONFIGPUBLIC_H_INCLUDED

    // ********************************************************************
    // *                      Includes
    // ********************************************************************
    #include "TypeCommon.h"
    // ********************************************************************
    // *                      Defines
    // ********************************************************************
    
    // ********************************************************************
    // *                      Types
    // ********************************************************************

    //-----------------------------ENUM TYPES-----------------------------//
    /// @brief Number of motor 
    typedef enum 
    {
        STDYWHL_MOTOR_ID_1 = 0,
        STDYWHL_MOTOR_ID_2,
        STDYWHL_MOTOR_ID_3,
        STDYWHL_MOTOR_ID_4,

        STDYWHL_MOTOR_ID_NB
    } t_eSTDYWHL_MotorId;

    /// @brief Fault ID set by user 
    typedef enum 
    {
        STDYWHL_FAULTID_NO_FAULT = 0,           //---- No fault detected ----//
        STDYWHL_FAULTID_FREQ_TOO_HIGH,          //---- Frequency too high ----//
        STDYWHL_FAULTID_OVER_VOLTAGE,           //---- Over voltage ----//
        STDYWHL_FAULTID_UNDER_VOLTAGE,          //---- Under voltage ----//
        STDYWHL_FAULTID_OVER_TEMPERATURE,       //---- Over temperature ----//
        STDYWHL_FAULTID_START_FAILURE,          //---- Start failure ----//
        STDYWHL_FAULTID_OVERCURRENT,            //---- Overcurrent ----//
        STDYWHL_FAULTID_SOFTWARE_EXCEPTION,     //---- Software exception ----//
        STDYWHL_FAULTID_ABSENCE,                //---- Absence with driver ----//
        STDYWHL_FAULTID_MSG_ERROR,              //---- msg error concerning with driver ----//
        STDYWHL_FAULTID_POSITION_ERROR,         //---- position not in Min & Max position given in cfg ----//
        STDYWHL_FAULTID_CALIBRATION_ERROR       //---- An error occured during calibration ----//
    } t_eSTDYWHL_FaultId;

    /// @brief Retrive indicator ID 
    typedef enum 
    {
        STDYWHL_INDICATOR_BUS_VOLTAGE = 0,          //---- Bus voltage (V) ----//
        STDYWHL_INDICATOR_DRV_BOARD_TEMPERATURE,    //---- Driver board temperature (°C) ----//
        STDYWHL_INDICATOR_MOTOR_TEMPERATURE,        //---- Motor temperature (°C) ----//
        STDYWHL_INDICATOR_POWER,                    //---- Power (W) ----//
        STDYWHL_INDICATOR_IA,                       //---- Current I ----//
        STDYWHL_INDICATOR_IB,                       //---- Current I_B ----//
        STDYWHL_INDICATOR_IC,                       //---- Current I_C ----//
        STDYWHL_INDICATOR_IALPHA,                   //---- Current I_Alpha ----//
        STDYWHL_INDICATOR_IBETA,                    //---- Current I_Beta ----//
        STDYWHL_INDICATOR_IQ,                       //---- Current I_Q ----//
        STDYWHL_INDICATOR_ID,                       //---- Current I_D ----//
        STDYWHL_INDICATOR_TARGET_IQ,                //---- Target I_Q ----//
        STDYWHL_INDICATOR_TARGET_ID,                //---- Target I_D ----//
        STDYWHL_INDICATOR_TARGET_VQ,                //---- Target V_Q ----//
        STDYWHL_INDICATOR_TARGET_VD,                //---- Target V_D ----//
        STDYWHL_INDICATOR_TARGET_VALPHA,            //---- Target V_Alpha ----//
        STDYWHL_INDICATOR_TARGET_VBETA,             //---- Target V_Beta ----//
        STDYWHL_INDICATOR_ELEC_ANGLE_ROTOR,         //---- Electrical angle of rotor (°) ----//
        STDYWHL_INDICATOR_MEC_ANGLE_ROTOR,          //---- Mechanical angle of rotor (°) ----//
        STDYWHL_INDICATOR_MEC_ANGLE_SHAFT,          //---- Mechanical angle of shaft (°) ----//
        STDYWHL_INDICATOR_SPEED_OUTPUT,             //---- Speed output (RPM) ----//
        STDYWHL_INDICATOR_OUTPUT_POWER,             //---- Output Power (W) ----//
    } t_eSTDYWHL_IndicatorId;
    /* CAUTION : Automatic generated code section for Enum: Start */

    /* CAUTION : Automatic generated code section for Enum: End */
    
   
    //-----------------------------STRUCT TYPES---------------------------//


    /* CAUTION : Automatic generated code section for Structure: Start */

    /* CAUTION : Automatic generated code section for Structure: End */

    // ********************************************************************
    // *                      Prototypes
    // ********************************************************************
        
    // ********************************************************************
    // *                      Variables
    // ********************************************************************

    //********************************************************************************
    //                      Public functions - Prototyupes
    //********************************************************************************
    
#endif // STDYWHL_CONFIGPUBLIC_H_INCLUDED
//************************************************************************************
// End of File
//************************************************************************************

/**
 *	@brief
 *	@note   
 *
 *
 *	@param[in] 
 *	@param[in]
 *	 
 *
 *
 */
