
Tests were conducted where
$k=10$, $K_d=1$, $K_p=6$,
$\Gamma=\text{diag} \left(1,10,10\right) $, the initial guess of a being $10\cdot a$ 

and $q_d$ was stepped between the values
$-60^\circ$, $+60^\circ$ and $0^\circ$.

<img width="600" height="800" alt="bilde" src="https://github.com/user-attachments/assets/9b439878-e5ce-4fcf-b5b5-6d2d37f7395c" />

The behaviour of the controller coefficient estimates:

<img width="1000" height="800" alt="bilde" src="https://github.com/user-attachments/assets/1dc3801d-22d2-4daf-a05a-b91a8e1b9bd5" />

A similar test was conducted, only now, measurement noise was added to q. 

<img width="600" height="800" alt="bilde" src="https://github.com/user-attachments/assets/f1159c23-2086-41c4-a4a2-91dea59d1ca5" />

If we in addition inspect the input, we get: 

<img width="600" height="800" alt="bilde" src="https://github.com/user-attachments/assets/35737faa-49ea-4ff5-ab2a-5f06e49d9d56" />

From this we can see an erratic behaviour of the input, where abrupt changes are quite common. This is fine for a simulation, but in practice, such a input would be difficult to achieve. In addition, if we zoom in, we can see that the input exhibits a zig-zagging pattern, which is known as chattering. This phenomenon is undesireable since it can put unecessary strain on our actuators. An image displaying the chattering effect:

<img width="832" height="582" alt="bilde" src="https://github.com/user-attachments/assets/ab2d68cb-9dc8-4975-8d8f-e0903d7ccffd" />

The chattering was dealt with by introducting a \sigma modification to the adapting law. However the erratic behaviour with the spikes is harder to address. Attempts here were made to send the input through a first order LP-filter, but this resulted in lag and ultimately instability.  

One other solution, instead of filtering the output from the adaptive controller, one could instead try to develop state estimation for q and $\dot{q}$, where the measurements is the noisy measurement of q. We could use a kalmanfilter. If we are to use a kalmanfilter, it would be best to use a discrete kalmanfilter, since it allows the measurements to arrive at distinct sampling instants, which is more realistic. However, it is problematic to combine my current continous model with a discrete model. 


