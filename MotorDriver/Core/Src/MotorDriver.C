/*
 * MotorDriver.C
 *
 *  Created on: 5 de out. de 2026
 *      Author: David Amorim Silva
 */

#include <MotorDriver.h>
#include <math.h>

extern void MX_ADC1_Init(void);

void SetInverter(ThreePhaseInverter* Inverter,  TIM_HandleTypeDef *TimersABC[], uint32_t ChannelABC[], GPIO_TypeDef *EnablePorts[], uint16_t EnablePins[], uint8_t PWMMode){
	for (uint8_t i=0;i<3;i++){
		Inverter->INTimer[i] = TimersABC[i];
		Inverter->INChannel[i] = ChannelABC[i];
		Inverter->ENPort[i] = EnablePorts[i];
		Inverter->ENPin[i] = EnablePins[i];
	};
	Inverter->BusVoltageADC_flag = 0;
	Inverter->dutyMode = PWMMode;
};

void SetPWM(TIM_HandleTypeDef *Timer, uint32_t Channel, float dutyCycle){
	uint32_t CCR = 0;
	uint32_t ARR = Timer->Instance->ARR;
	if(dutyCycle<0) dutyCycle = 0;

	if(dutyCycle<1){
		CCR = ARR*dutyCycle;
	} else{
		CCR = ARR;
	}

	__HAL_TIM_SET_COMPARE(Timer, Channel, CCR);
}

void setEncoder(Encoder *encoder, TIM_HandleTypeDef *Timer,uint16_t PPR ){
    encoder->Timer = Timer;
    encoder->PPR = PPR;
    encoder->CPR = (uint32_t)PPR * 4; // O Modo Encoder do STM32 (TI12) conta nas bordas de subida e descida de A e B
    encoder->MechanicalAngle = 0.0f;
    encoder->MechanicalCounter = 0;

    __HAL_TIM_SET_COUNTER(Timer, 0);

    // Inicializa o periférico de hardware do Timer em Encoder Mode
    HAL_TIM_Encoder_Start(Timer, TIM_CHANNEL_ALL);
}

void SetCurrentSensor (Current_sensor *Sensor, ADC_HandleTypeDef *ADCHandler, uint32_t ADCChannel, float CurrentGain ){
	Sensor->ADCHandler = ADCHandler;
	Sensor->channel = ADCChannel;
	Sensor->currentGain = CurrentGain;
}

void SetMotorParameters(Motor *PMSM , float L, float Phy, float Kt,float Telmax, float Imax, float Vmax, uint8_t PolePairs, Encoder *encoder){
	PMSM->L = L;
	PMSM->Phy_nom = Phy;
	PMSM->TelMax = Telmax;
	PMSM->Imax = Imax;
	PMSM->PP=PolePairs;
	PMSM->ControllerFlag = 0;
	PMSM->AngularSpeed = 0;
	PMSM->encoder = encoder;
	PMSM->Kt = Kt;
	PMSM->Vmax = Vmax;
	PMSM->tel_ref_prev = 0;
	PMSM->m_error_prev = 0;
	PMSM->e_v_q_prev = 0;
	PMSM->e_v_d_prev = 0;
	PMSM->e_error_d_prev = 0;
	PMSM->e_error_q_prev = 0;
	PMSM->PrintFlag = 0;
}

void SetMotorFOC(Motor *PMSM, ThreePhaseInverter* Inverter, float ElectricalController[],float MechanicalController[], Current_sensor *PhaseA, Current_sensor *PhaseB ,uint32_t ElectricalTs, uint32_t MechanicalTs){
	for(uint8_t i=0;i<2;i++){
		PMSM->Electrical_controller[i] =ElectricalController[i];
		PMSM->Mechanical_controller[i] =MechanicalController[i];
	};
	PMSM->Inverter = Inverter;
	PMSM->PhaseA = PhaseA;
	PMSM->PhaseB = PhaseB;
	PMSM->id=0;
	PMSM->iq=0;
	PMSM->ControllerFlag = 2;
	PMSM->MechanicalTsRatio = MechanicalTs/ElectricalTs;
	PMSM->MechTs = MechanicalTs;
	PMSM->elecTs = ElectricalTs;
	PMSM->controller_counter = PMSM->MechanicalTsRatio - 1;
}

void SetMotorClassicalDTC(Motor *PMSM, float HyteresysBands[],float MechanicalController[], Current_sensor *PhaseA, Current_sensor *PhaseB,uint32_t ElectricalTs, uint32_t MechanicalTs){
	for(uint8_t i=0;i<2;i++){
		PMSM->HysteresysBands[i] =HyteresysBands[i];
		PMSM->Mechanical_controller[i] =MechanicalController[i];
	};
	PMSM->PhaseA = PhaseA;
	PMSM->PhaseB = PhaseB;
	PMSM->ialfa=0;
	PMSM->ibeta=0;
	PMSM->ControllerFlag = 3;
	PMSM->MechanicalTsRatio = MechanicalTs/ElectricalTs;
}

void SetMotorSixStep(Motor *PMSM, float MechanicalController[], uint32_t MechanicalTs, uint32_t InterruptTs){
	for (uint8_t i=0;i<2;i++){
		PMSM->Mechanical_controller[i] = MechanicalController[i];
	};
	PMSM->ControllerFlag = 1;
	PMSM->MechanicalTsRatio = MechanicalTs/InterruptTs;
}



void SVPWM(float Va, float Vb, float Vc, float Vmax ,float dutyCycles[]){
	Va=(Va/Vmax);
	Vb=(Vb/Vmax);
	Vc=(Vc/Vmax);
	float Vbiggest = Va;
	if(Vb> Vbiggest) Vbiggest = Vb;
	if(Vc>Vbiggest) Vbiggest = Vc;

	float Vmin = Va;
	if(Vb< Vmin) Vmin = Vb;
	if(Vc< Vmin) Vmin = Vc;

	float V_offset = -0.5f*(Vbiggest + Vmin);

	float va_mod = 1.1547*(Va + V_offset);
	float vb_mod = 1.1547*(Vb + V_offset);
	float vc_mod = 1.1547*(Vc + V_offset);


	dutyCycles[0] = 0.5f*(va_mod+1);
	dutyCycles[1] = 0.5f*(vb_mod+1);
	dutyCycles[2] = 0.5f*(vc_mod+1);

}

void ApplyVoltageVector (Motor *PMSM, float Vd, float Vq, float Vmax, float angleRad){
	float Valfa = 0;
	float Vbeta = 0;
	float Va=0;
	float Vb =0;
	float Vc =0;
	float SinCos[2] = {0,0};
	SinCos[0] = arm_sin_f32(angleRad);
	SinCos[1] = arm_cos_f32(angleRad);
	arm_inv_park_f32(Vd, Vq, &Valfa, &Vbeta, SinCos[0], SinCos[1]);
	arm_inv_clarke_f32(Valfa, Vbeta, &Va, &Vb);
	Vc = -1*(Va+Vb);
	float dutyCycles[3] = {0,0,0};
	SVPWM(Va,Vb,Vc,Vmax,dutyCycles);
	for(uint8_t i=0;i<3;i++){
		HAL_GPIO_WritePin(PMSM->Inverter->ENPort[i], PMSM->Inverter->ENPin[i], GPIO_PIN_SET); // Passar função para "enable" de FOC
		SetPWM(PMSM->Inverter->INTimer[i], PMSM->Inverter->INChannel[i], dutyCycles[i]);
	}

}

void AlignMotor (Motor *PMSM, float Valign){
	ApplyVoltageVector(PMSM, Valign, 0.0f, PMSM->Vmax, TWOPI * 0.25f);
	HAL_Delay(400);


	ApplyVoltageVector(PMSM, Valign, 0.0f, PMSM->Vmax, 0.0f);
	HAL_Delay(1000);

	// 3. Com o rotor AINDA TRAVADO magneticamente em 0, zera o timer e sincroniza os acumuladores
	__HAL_TIM_SET_COUNTER(PMSM->encoder->Timer, 0);
	PMSM->encoder->LastPulseCnt = 0;
	PMSM->encoder->AbsolutePositon = 0;
	PMSM->encoder->MechanicalAngle = 0.0f;
	PMSM->encoder->ElectricalAngle = 0.0f;
	PMSM->encoder->MechanicalCounter = 0;

	// 4. Desliga a tensão de alinhamento
	ApplyVoltageVector(PMSM, 0.0f, 0.0f, PMSM->Vmax, 0.0f);
	HAL_Delay(50);
}


uint32_t ReadADC_Channel(ADC_HandleTypeDef *hadc, uint32_t channel) {
    ADC_ChannelConfTypeDef sConfig = {0};

    // Configuração do canal desejado para amostragem regular
    sConfig.Channel      = channel;
    sConfig.Rank         = ADC_REGULAR_RANK_1;      // Primeiro lugar na sequência regular
    sConfig.SamplingTime = ADC_SAMPLETIME_12CYCLES_5; // Tempo de amostragem adequado para estabilidade AVALIAR TEMPO DE AMOSTRAGEM PARA SISTEMA
    sConfig.SingleDiff   = ADC_SINGLE_ENDED;         // Modo de entrada simples (Single-ended)
    sConfig.OffsetNumber = ADC_OFFSET_NONE;

    if (HAL_ADC_ConfigChannel(hadc, &sConfig) != HAL_OK) {
        return 0; // Falha na configuração do canal
    }

    // Dispara a conversão no canal recém-configurado
    HAL_ADC_Start(hadc);
    if (HAL_ADC_PollForConversion(hadc, 10) == HAL_OK) {
        uint32_t val = HAL_ADC_GetValue(hadc);
        HAL_ADC_Stop(hadc);
        return val;
    }

    HAL_ADC_Stop(hadc);
    return 0;
}





void CalibrateCurrentOffset(Motor *PMSM){
    ADC_HandleTypeDef *hadc = PMSM->PhaseA->ADCHandler;
    TIM_HandleTypeDef *htim = PMSM->Inverter->INTimer[0]; // TIM1

    // Garante que não há nenhuma corrente induzida pelas fases
    for (uint8_t i = 0; i < 3; i++){
        SetPWM(PMSM->Inverter->INTimer[i], PMSM->Inverter->INChannel[i], 0.0f);
        HAL_GPIO_WritePin(PMSM->Inverter->ENPort[i], PMSM->Inverter->ENPin[i], GPIO_PIN_RESET);
    }
    HAL_Delay(10);

    // Deine ponto de disparo da interrupção
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_5, htim->Instance->ARR - 5);
    HAL_TIM_PWM_Start(htim, TIM_CHANNEL_5);

    // Limpa as flags de interrupção
    __HAL_ADC_CLEAR_FLAG(hadc, ADC_FLAG_JEOS | ADC_FLAG_JEOC);
    HAL_ADCEx_InjectedStart(hadc);

    uint32_t sumA = 0;
    uint32_t sumB = 0;
    uint16_t valid_samples = 0;

    for (uint16_t s = 0; s < CALIBRATION_SAMPLES; s++){
        uint32_t timeout = 50000;
        while ((__HAL_ADC_GET_FLAG(hadc, ADC_FLAG_JEOS) == 0UL) && (timeout > 0UL)) {
            timeout--;
        }

        if (timeout > 0UL) {
            __HAL_ADC_CLEAR_FLAG(hadc, ADC_FLAG_JEOS | ADC_FLAG_JEOC);
            sumA += HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
            sumB += HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
            valid_samples++;
        }
    }

    HAL_ADCEx_InjectedStop(hadc);

    if (valid_samples > 0){
        PMSM->PhaseA->Offset = sumA / valid_samples;
        PMSM->PhaseB->Offset = sumB / valid_samples;
    } else {
    	//Indicativos de erro
        PMSM->PhaseA->Offset = 9999;
        PMSM->PhaseB->Offset = 9999;
    }
}


void ReadMotorCurrents(Motor *PMSM, float *I_a, float *I_b){
    uint32_t rawA = HAL_ADCEx_InjectedGetValue(PMSM->PhaseA->ADCHandler, ADC_INJECTED_RANK_1);
    uint32_t rawB = HAL_ADCEx_InjectedGetValue(PMSM->PhaseB->ADCHandler, ADC_INJECTED_RANK_2);

    int32_t diffA = (int32_t)rawA - (int32_t)PMSM->PhaseA->Offset;
    int32_t diffB = (int32_t)rawB - (int32_t)PMSM->PhaseB->Offset;

    float v_sense_A = ((float)diffA * VDDA) / ADCSTEPS;
    float v_sense_B = ((float)diffB * VDDA) / ADCSTEPS;

    *I_a = v_sense_A * PMSM->PhaseA->currentGain;
    *I_b = v_sense_B * PMSM->PhaseB->currentGain;
}

void updateEncoder(Motor *PMSM){
	uint16_t curr_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(PMSM->encoder->Timer);

	// Se com Vq = 2 o motor travar em vez de girar, inverta o sinal adicionando '-' antes de (int16_t)
	int16_t count = (int16_t)(curr_cnt - PMSM->encoder->LastPulseCnt);
	PMSM->encoder->LastPulseCnt = curr_cnt;

	int32_t cpr = (int32_t)PMSM->encoder->CPR; // Cast explícito para int32_t!
	PMSM->encoder->AbsolutePositon += (int32_t)count;

	// Loop while com cpr em int32_t impede o bug de promoção para uint32_t!
	while (PMSM->encoder->AbsolutePositon >= cpr){
		PMSM->encoder->AbsolutePositon -= cpr;
	}
	while (PMSM->encoder->AbsolutePositon < 0){
		PMSM->encoder->AbsolutePositon += cpr;
	}

	PMSM->encoder->MechanicalAngle = ((float)PMSM->encoder->AbsolutePositon * TWOPI) / (float)cpr;

	int32_t elecCount = (PMSM->encoder->AbsolutePositon * (int32_t)PMSM->PP) % cpr;
	if (elecCount < 0) elecCount += cpr;

	PMSM->encoder->ElectricalAngle = ((float)elecCount * TWOPI) / (float)cpr;

	PMSM->encoder->MechanicalCounter += count;
}
//Mode == 0 -> Torque control // Mode == 1 -> Speed control
void updateFOCController(Motor *PMSM, float ref, uint8_t mode){
	float ia=0,ib=0,ialfa = 0,ibeta = 0,id =0,iq=0;
	float e_errord =0, e_errorq = 0, m_error = 0, vdref=0, vqref=0; //Declarando erros mecânicos e elétricos
	float tel_ref=0;
	updateEncoder(PMSM);
	ReadMotorCurrents(PMSM, &ia, &ib);
	PMSM->ia = ia;
	PMSM->ib = ib;
	arm_clarke_f32(ia, ib,&ialfa ,&ibeta);
	PMSM->ialfa = ialfa;
	PMSM->ibeta = ibeta;
	arm_park_f32(PMSM->ialfa, PMSM->ibeta, &id, &iq, arm_sin_f32(PMSM->encoder->ElectricalAngle), arm_cos_f32(PMSM->encoder->ElectricalAngle));
	PMSM->id = id;
	PMSM->iq = iq;

	if(PMSM->controller_counter>= PMSM->MechanicalTsRatio - 1){

		PMSM->controller_counter = 0;
		PMSM->AngularSpeed = (PMSM->encoder->MechanicalCounter*TWOPI)/(PMSM->MechTs*0.000001f*PMSM->encoder->CPR);
		PMSM->encoder->MechanicalCounter = 0;
		if (mode ==0){
				PMSM->iqref = 0.66666f*(ref/(PMSM->PP*PMSM->Phy_nom)); // (2/3)*(Tel/Kt)
		} else if (mode == 1){
			m_error = ref - PMSM->AngularSpeed;
			tel_ref = PMSM->tel_ref_prev + PMSM->Mechanical_controller[0]*m_error -  PMSM->Mechanical_controller[1]*PMSM->m_error_prev;
			PMSM->m_error_prev =  m_error;
				if (tel_ref> PMSM->TelMax){
					tel_ref = PMSM->TelMax;
				} else if (tel_ref< -PMSM->TelMax){
					tel_ref = -PMSM->TelMax;
				}
			PMSM->tel_ref_prev = tel_ref;
			PMSM->iqref =  0.66666f*tel_ref/(PMSM->PP*PMSM->Phy_nom);
		}
		PMSM->PrintFlag = 1;
	}
	e_errord = -PMSM->id;
	if(PMSM->iqref > PMSM->Imax){
		PMSM->iqref = PMSM->Imax;
	} else if (PMSM->iqref < -PMSM->Imax) {
		PMSM->iqref = -PMSM->Imax;
	}


	e_errorq = PMSM->iqref - PMSM->iq;
	//Implementar contrlador eletrico + SVPWM
	vdref = PMSM->e_v_d_prev + PMSM->Electrical_controller[0]*e_errord - PMSM->Electrical_controller[1]*PMSM->e_error_d_prev;
	vqref = PMSM->e_v_q_prev + PMSM->Electrical_controller[0]*e_errorq - PMSM->Electrical_controller[1]*PMSM->e_error_q_prev;


	PMSM->e_error_d_prev = e_errord;
	PMSM->e_error_q_prev = e_errorq;



	if (vdref > PMSM->Vmax){
		vdref = PMSM->Vmax;
	} else if (vdref < -PMSM->Vmax){
		vdref = -PMSM->Vmax;
	}
	PMSM->e_v_d_prev = vdref;

	if (vqref > PMSM->Vmax){
		vqref = PMSM->Vmax;
	} else if (vqref < -PMSM->Vmax){
		vqref = -PMSM->Vmax;
	}
	PMSM->e_v_q_prev = vqref;


	vdref = vdref - PMSM->PP * PMSM->AngularSpeed * PMSM->L * PMSM->iq;
	vqref = vqref + PMSM->PP * PMSM->AngularSpeed * (PMSM->L * PMSM->id + PMSM->Phy_nom);


	//vdref = 0;
	//vqref = 2;

	ApplyVoltageVector(PMSM, vdref, vqref, PMSM->Vmax, PMSM->encoder->ElectricalAngle);
	PMSM->controller_counter += 1;
	//ApplyVoltageVector(PMSM, 2, 0,  PMSM->Vmax, 0);

}

void SetInverterBusVoltage(ThreePhaseInverter *Inverter, float BusVoltage){
	Inverter->Bus_voltage = BusVoltage;
}

void SetInverterBusVoltageADC(ThreePhaseInverter *Inverter, ADC_HandleTypeDef *ADCHandler, uint32_t ADCChannel){
	Inverter->Busvoltage_ADCHandler = ADCHandler;
	Inverter->BusvoltageADC_channel = ADCChannel;
}

void UpdateBusvoltage(Motor *PMSM){
	if (PMSM->Inverter->Busvoltage_ADCHandler == NULL){
		return ;
	}
	float bus_voltage = ReadADC_Channel(PMSM->Inverter->Busvoltage_ADCHandler, PMSM->Inverter->BusvoltageADC_channel)*PMSM->Inverter->Bus_voltage_converter_gain;
	PMSM->Inverter->Bus_voltage = bus_voltage;
	PMSM->Vmax = bus_voltage/SQRT3;
}


int32_t DetectAndConfigEncoderPPR(Motor *PMSM, float Valign) {
    TIM_HandleTypeDef *htim = PMSM->encoder->Timer;


    __HAL_TIM_SET_AUTORELOAD(htim, 0xFFFF);


    ApplyVoltageVector(PMSM, Valign, 0.0f, PMSM->Vmax, TWOPI * 0.25f);
    HAL_Delay(400);


    ApplyVoltageVector(PMSM, Valign, 0.0f, PMSM->Vmax, 0.0f);
    HAL_Delay(800);

    __HAL_TIM_SET_COUNTER(htim, 32768);
    HAL_Delay(20);
    int32_t start_cnt = (int32_t)__HAL_TIM_GET_COUNTER(htim);

    const uint32_t steps_per_elec_rev = 200;
    uint32_t total_steps = (uint32_t)PMSM->PP * steps_per_elec_rev;

    for (uint32_t step = 0; step <= total_steps; step++) {
        float elec_rev_fraction = (float)(step % steps_per_elec_rev) / (float)steps_per_elec_rev;
        float theta_e = elec_rev_fraction * TWOPI;

        ApplyVoltageVector(PMSM, Valign, 0.0f, PMSM->Vmax, theta_e);
        HAL_Delay(2);
    }

    ApplyVoltageVector(PMSM, Valign, 0.0f, PMSM->Vmax, 0.0f);
    HAL_Delay(800);

    int32_t end_cnt = (int32_t)__HAL_TIM_GET_COUNTER(htim);
    int32_t delta_counts = end_cnt - start_cnt;

    uint32_t measured_cpr = (delta_counts >= 0) ? (uint32_t)delta_counts : (uint32_t)(-delta_counts);
    uint16_t measured_ppr = (uint16_t)(measured_cpr / 4U);

    if (measured_ppr > 0) {
        PMSM->encoder->PPR = 4096;
        PMSM->encoder->CPR = 16384;
    }

    __HAL_TIM_SET_COUNTER(htim, 0);
    PMSM->encoder->LastPulseCnt = 0;
    PMSM->encoder->AbsolutePositon = 0;
    PMSM->encoder->MechanicalAngle = 0.0f;
    PMSM->encoder->ElectricalAngle = 0.0f;
    PMSM->encoder->MechanicalCounter = 0;

    // 11. Desliga as fases do motor
    ApplyVoltageVector(PMSM, 0.0f, 0.0f, PMSM->Vmax, 0.0f);
    HAL_Delay(50);

    // Retorna o delta bruto
    return delta_counts;
}

void updateFOCController2(Motor *PMSM, float ref, uint8_t mode){
	float ia=0,ib=0,ialfa = 0,ibeta = 0,id =0,iq=0;
	float e_errord =0, e_errorq = 0, m_error = 0, vdref=0, vqref=0; //Declarando erros mecânicos e elétricos
	float tel_ref=0;
	updateEncoder(PMSM);
	ReadMotorCurrents(PMSM, &ia, &ib);
	PMSM->ia = ia;
	PMSM->ib = ib;
	arm_clarke_f32(ia, ib,&ialfa ,&ibeta);
	PMSM->ialfa = ialfa;
	PMSM->ibeta = ibeta;
	arm_park_f32(PMSM->ialfa, PMSM->ibeta, &id, &iq, arm_sin_f32(PMSM->encoder->ElectricalAngle), arm_cos_f32(PMSM->encoder->ElectricalAngle));
	PMSM->id = id;
	PMSM->iq = iq;

	if(PMSM->controller_counter>= PMSM->MechanicalTsRatio - 1){

		PMSM->controller_counter = 0;
		PMSM->AngularSpeed = (PMSM->encoder->MechanicalCounter*TWOPI)/(PMSM->MechTs*0.000001f*PMSM->encoder->CPR);
		PMSM->encoder->MechanicalCounter = 0;
		if (mode ==0){
				PMSM->iqref = 0.66666f*(ref/(PMSM->PP*PMSM->Phy_nom)); // (2/3)*(Tel/Kt)
		} else if (mode == 1){
			m_error = ref - PMSM->AngularSpeed;
			//Implementar controaldor mecânico
			tel_ref = PMSM->tel_ref_prev + PMSM->Mechanical_controller[0]*m_error -  PMSM->Mechanical_controller[1]*PMSM->m_error_prev;
			PMSM->m_error_prev =  m_error;
			//Saturando o torque
				if (tel_ref> PMSM->TelMax){
					tel_ref = PMSM->TelMax;
				} else if (tel_ref< -PMSM->TelMax){
					tel_ref = -PMSM->TelMax;
				}
			PMSM->tel_ref_prev = tel_ref;
			PMSM->iqref =  0.66666f*tel_ref/(PMSM->PP*PMSM->Phy_nom);
		}
		PMSM->PrintFlag = 1;
	}
	e_errord = -PMSM->id;
	if(PMSM->iqref > PMSM->Imax){
		PMSM->iqref = PMSM->Imax;
	} else if (PMSM->iqref < -PMSM->Imax) {
		PMSM->iqref = -PMSM->Imax;
	}


	e_errorq = PMSM->iqref - PMSM->iq;
	//Implementar contrlador eletrico + SVPWM
	vdref = PMSM->e_v_d_prev + PMSM->Electrical_controller[0]*e_errord - PMSM->Electrical_controller[1]*PMSM->e_error_d_prev;
	vqref = PMSM->e_v_q_prev + PMSM->Electrical_controller[0]*e_errorq - PMSM->Electrical_controller[1]*PMSM->e_error_q_prev;


	PMSM->e_error_d_prev = e_errord;
	PMSM->e_error_q_prev = e_errorq;



	if (vdref > PMSM->Vmax){
		vdref = PMSM->Vmax;
	} else if (vdref < -PMSM->Vmax){
		vdref = -PMSM->Vmax;
	}
	PMSM->e_v_d_prev = vdref;

	if (vqref > PMSM->Vmax){
		vqref = PMSM->Vmax;
	} else if (vqref < -PMSM->Vmax){
		vqref = -PMSM->Vmax;
	}
	PMSM->e_v_q_prev = vqref;


	vdref = vdref - PMSM->PP * PMSM->AngularSpeed * PMSM->L * PMSM->iq;
	vqref = vqref + PMSM->PP * PMSM->AngularSpeed * (PMSM->L * PMSM->id + PMSM->Phy_nom);


	//vdref = 0;
	//vqref = 2;

	//ApplyVoltageVector(PMSM, vdref, vqref, PMSM->Vmax, PMSM->encoder->ElectricalAngle);
	for(uint8_t i = 0;i<3;i++){
		HAL_GPIO_WritePin(PMSM->Inverter->ENPort[i], PMSM->Inverter->ENPin[i], 0);
	}
	PMSM->controller_counter += 1;
	//ApplyVoltageVector(PMSM, 2, 0,  PMSM->Vmax, 0);

}




