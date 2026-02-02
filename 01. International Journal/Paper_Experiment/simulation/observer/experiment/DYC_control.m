function Mz=DYC_control(k_cmd,k_lpf,kp_k,ki_k,k_sum_lmt,interrupt_Tsmp)
    k_err = k_cmd - k_lpf;
	k_sum_val=k_sum_val+(k_err*ki_k)*Interrupt_Tsmp;
	
	if(k_sum_val > k_sum_lmt)			
        k_sum_val = k_sum_lmt;
    end
    if(k_sum <= -k_sum_lmt)	
        k_sum_val= -k_sum_lmt;
    end
    Mz = Kp_k*k_err + k_sum_val;	
