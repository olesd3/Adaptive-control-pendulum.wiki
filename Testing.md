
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

One other solution, instead of filtering the output from the adaptive controller, one could instead try to develop state estimation for q and $\dot{q}$, where the measurements is the noisy measurement of q. We could use a kalmanfilter. If we are to use a kalmanfilter, it would be best to use a discrete kalmanfilter, since it allows the measurements to arrive at distinct sampling instants, which is more realistic. In a model-based kalman filter, one has to state the system matrix A. One can also choose an optional input matrix B. With our pendulum system, the state matrices A and B could be obtained from the pendulum equation. However since we impose that the physical parameters are unknown, this is more difficult. Furthermore, our adaptive algorithm is direct, meaning we can't for certain know that the controller coefficients converge to the right values, and can thus through algebra obtain the physical parameters. 

It would then be advantageous to use an observer/filter that didn't require a detailed system model. The most prominent choices would then be either to use a mass-damper surrogate model or to use a alpha-beta filter. According to ChatGPT, both are used in practice. A mass-damper is used when you want aggressive noise suppression, motion is intermittent or slow and you want tuning simplicity. The alpha-beta observer is used when you opt for minimum phase lag, the velocity is frequently non-zero, and you want good transient tracking. In our case, since we have a quite small pendulum, where the velocity can reach high values, it makes more sense to go for an alpha-beta filter.

An attempt was made to implement a discrete time alpha-beta filter. This however made the simulation stop prematurely, the reason being an unbounded derivative state in the adaptive law. Upon further inspection, it could be seen that the velocity behaved quite erratically. This makes it so that we can't feed it back into the feedback laws. 

An attempt was made to implement a continous kalman filter using a mass-damper surrogate model, $\tau \ddot{q} + \dot{q} = w$ where $\tau$ is a time constant and w is the process noise. The system becomes:

$$
\begin{aligned}
x &=
\begin{bmatrix}
x \\ 
v \\
\end{bmatrix}^{T},
&
\dot x &= A x + B u,
&
y &= C x,
\\
A &=
\begin{bmatrix}
0 & 1 \\
0 & -\frac{1}{\tau} \\
\end{bmatrix},
&
B &=
\begin{bmatrix}
0 \\
\frac{1}{\tau}
\end{bmatrix}^{T},
&
C &= \left[1  \\ 0\right],
\quad
D = 0
\end{aligned}
$$

This result of this was large oscillations in the estimated value for q. This is probably due to the fact that the feedback connection with the rest of the controllaw and adaptation law becomes unstable. It was better to use the noisy measurements directly, even without something as simple as a lowpass filter. This made it so that the input was noisy, but the closed loop behavior was atleast stable. 

To avoid that the limit on bandwidth be computational, the P.D-like terms may be calculated at a faster sampling rate, or may be implented using analog circuitry. Accordingly, the actual implementation may involve multiple time-scales, with the P.D.-like terms computed the most often, the feedforward terms computed at a slower rate, and the parameter update performed at a yet slower sampling rate. 

