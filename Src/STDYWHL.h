/**
 * @file        STDYWHL.h
 * @brief       Driver Module for Driver STDYWHL.
 * @note        TemplateDetailsDescription.\n
 *
 * @author      sde
 * @date        23/01/2025
 * @version     1.0
 */
  
#ifndef STDYWHL_H_INCLUDED
#define STDYWHL_H_INCLUDED

    // ********************************************************************
    // *                      Includes
    // ********************************************************************
    #include "./STDYWHL_ConfigPublic.h"
    // ********************************************************************
    // *                      Defines
    // ********************************************************************
    
    // ********************************************************************
    // *                      Types
    // ********************************************************************
    ///@brief control motor type 
    typedef enum
    {
        STDYWHL_CTRL_TYPE_VELOCITY = 0,         //---- Motor Velocity Control
        STDYWHL_CTRL_TYPE_POSITION,             //---- Motor Position Control
        STDYWHL_CTRL_TYPE_TORQUE,               //---- Motor Torque Control

        STDYWHL_CTRL_TYPE_NB
    } t_eSTDYWHL_CtrlType;

    ///@brief enum for motorr state
    typedef enum 
    {
        STDYWHL_MTR_STS_OFF = 0,                    //---- Set motor state OFF ----//
        STDYWHL_MTR_STS_ON_CTRL,                 //---- Set motor state ON for control (torque, speed, position) ----//
        STDYWHL_MTR_STS_ON_CALIB,                 //---- Set motor state ON for calibration ----//

        STDYWHL_MTR_STS_NB
    } t_eSTDYWHL_MtrSts;
    /* CAUTION : Automatic generated code section for Enum: Start */

    /* CAUTION : Automatic generated code section for Enum: End */
   
    //-----------------------------STRUCT TYPES---------------------------//

    /* CAUTION : Automatic generated code section for Structure: Start */

    /* CAUTION : Automatic generated code section for Structure: End */
    ///@brief Union for command set point 
    typedef union 
    {
        t_float32 velocity_f32;             //---- setpoint is velocity ----//
        t_float32 position_f32;             //---- setpoint is position ----//
        t_float32 torque_f32;               //---- setpoint is torque ----//
    } t_uSTDYWHL_MotorCmd;

    typedef struct
    {
        /* Limits */
        t_float32 posMin_rad;
        t_float32 posMax_rad;
        t_uint16 velMax_rpm;
        t_uint8 ratedCurrent_A;
        t_uint32 pwmFrequency_Hz;
        t_uint8 currentMax_A;
        t_uint8 underVoltage_V;
        t_uint8 overVoltage_V;
        t_uint8 gearRatio_u8;

        /* Control gains */
        t_float32 kpPos;
        t_float32 kiPos;
        t_float32 kdPos;
        t_float32 kpVel;
        t_float32 kiVel;

        /* Motor / encoder setup */
        t_uint16 polePairs_u16;
        t_uint16 encoderCpr_u16;
        t_bool invertDirection_b;
        t_bool invertEncoder_b;

        /* Runtime options */
        t_bool sendPrm_b;               //----- flag to know if we have to send parameter ----//
        t_bool sendCtrlGains_b;         //----- flag to know if we have to send control PID ----//
        t_bool enableSoftLimits_b;      //----- enable software limit and diagnostic ----//
        t_bool enableTorqueLimit_b;     //----- enable torque limit and diagnostic ----//
    } t_sSTDYWHL_MotorCfg;

    /**
     * @brief Callback user when fault detected 
     * 
     * ----------------------------------------------------------------------------
     * @param[in] f_mtrID_e : Motor ID
     * @param[in] f_faultID_e : Fault ID
     * ----------------------------------------------------------------------------
     * @return None
     */ 
    typedef void t_cbSTDYWHL_ErrorCallback(t_eSTDYWHL_MotorId f_mtrID_e, t_eSTDYWHL_FaultId f_faultID_e);

    // ********************************************************************
    // *                      Prototypes
    // ********************************************************************
        
    // ********************************************************************
    // *                      Variables
    // ********************************************************************

    /**
     *
     *	@brief
    *	@note   
    *
    *
    *	@param[in] 
    *	@param[out]
    *	 
    *
    *
    */
    t_eReturnCode STDYWHL_Init(void);

    /**
     *
     *	@brief
    *	@note   
    *
    *
    *	@param[in] 
    *	@param[out]
    *	 
    */
    t_eReturnCode STDYWHL_Cyclic(void);

    /**
     * @brief Function to set the module state 
     * 
     * ----------------------------------------------------------------------------
     * @param[in]  f_State_pe : the value, value from @ref t_eCyclicModState
     * ----------------------------------------------------------------------------
     * @return @ref t_eReturnCode
     */ 
    t_eReturnCode STDYWHL_GetState(t_eCyclicModState *f_State_pe);
    /**
     * @brief Function to set the module state 
     * 
     * ----------------------------------------------------------------------------
     * @param[in]  f_State_e : the value, value from @ref t_eCyclicModState
     * ----------------------------------------------------------------------------
     * @return @ref t_eReturnCode
     */ 
    t_eReturnCode STDYWHL_SetState(t_eCyclicModState f_State_e);
    /**
     * @brief Function to set the module state 
     * 
     * ----------------------------------------------------------------------------
     * @param[in]  f_State_e : the value, value from @ref t_eCyclicModState
     * ----------------------------------------------------------------------------
     * @return @ref t_eReturnCode
     */ 
    t_eReturnCode STDYHWHL_Set_MtrConfiguration(t_eSTDYWHL_MotorId f_mtrID_e, t_sSTDYWHL_MotorCfg f_mtrCfg_s);
    /**
     * @brief Function to set the module state 
     * 
     * ----------------------------------------------------------------------------
     * @param[in]  f_mtrID_e : motor id, value from @ref t_eSTDYWHL_MotorId
     * @param[in]  f_mtrSts_e : motor state, value from @ref t_eSTDYWHL_MtrSts
     * ----------------------------------------------------------------------------
     * @return @ref t_eReturnCode
     */
    t_eReturnCode STDYWHL_Set_MtrSts(t_eSTDYWHL_MotorId f_mtrID_e, t_eSTDYWHL_MtrSts f_mtrSts_e);
    /**
     * @brief Function to set the module state 
     * 
     * ----------------------------------------------------------------------------
     * @param[in]  f_mtrID_e : motor id, value from @ref t_eSTDYWHL_MotorId
     * @param[in]  f_ctrlType_e : control type, value from @ref t_eSTDYWHL_CtrlType
     * @param[in]  f_ctrlType_e : control setpoint, value from @ref t_uSTDYWHL_MotorCmd
     * ----------------------------------------------------------------------------
     * @return @ref t_eReturnCode
     */
    t_eReturnCode STDYWHL_Set_MtrSetPoint(  t_eSTDYWHL_MotorId f_mtrID_e,
                                            t_eSTDYWHL_CtrlType f_ctrlType_e,
                                            t_uSTDYWHL_MotorCmd f_mtrSetPoint_u);
    /**
     * @brief Function to set the module state 
     * 
     * ----------------------------------------------------------------------------
     * @param[in]  f_mtrID_e : motor id, value from @ref t_eSTDYWHL_MotorId
     * @param[in]  f_mtrSts_e : motor state, value from @ref t_eSTDYWHL_MtrSts
     * ----------------------------------------------------------------------------
     * @return @ref t_eReturnCode
     */
    t_eReturnCode STDYWHL_Get_MtrSts(t_eSTDYWHL_MotorId f_mtrID_e, t_eSTDYWHL_MtrSts *f_mtrSts_pe);
    /**
     * @brief Function to set the module state 
     * 
     * ----------------------------------------------------------------------------
     * @param[in]  f_mtrID_e : motor id, value from @ref t_eSTDYWHL_MotorId
     * @param[in]  f_ctrlType_e : control type, value from @ref t_eSTDYWHL_CtrlType
     * @param[in]  f_ctrlType_e : control setpoint, value from @ref t_uSTDYWHL_MotorCmd
     * ----------------------------------------------------------------------------
     * @return @ref t_eReturnCode
     */
    t_eReturnCode STDYWHL_Get_MtrSetPoint(  t_eSTDYWHL_MotorId f_mtrID_e,
                                            t_eSTDYWHL_CtrlType * f_ctrlType_pe,
                                            t_uSTDYWHL_MotorCmd * f_mtrSetPoint_pu);
    /**
     * @brief Function to get information send by motor
     * 
     * ----------------------------------------------------------------------------
     * @param[in]  f_mtrID_e : motor id, value from @ref t_eSTDYWHL_MotorId
     * @param[in]  f_temperature_f32 : container for motor temperature feedback
     * @param[in]  f_velocity_rads : container for motor velocity feedback
     * @param[in]  f_position_rad : container for motor position feedback
     * @param[in]  f_torque_nm : container for motor torque feedback
     * ----------------------------------------------------------------------------
     * @return @ref t_eReturnCode
     */
    t_eReturnCode STDYWHL_Get_MtrFeedbackValue( t_eSTDYWHL_MotorId f_mtrID_e,
                                                t_float32 * f_temperature_f32,
                                                t_float32 * f_velocity_rads,
                                                t_float32 * f_position_rad,
                                                t_float32 * f_torque_nm);

    //********************************************************************************
    //                      Public functions - Prototyupes
    //********************************************************************************
    
#endif // LIBRAMP_H_INCLUDED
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
