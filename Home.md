The equation for the pendulum is given by:  

$$ml^{2} \ddot{q} + \beta \dot{q} + mgl\sin(q)=\tau$$

The goal is to design a controller such that the pendulum follows a desired path, or settles at a specified setpoint. I started this project mostly as a theoretical exercise, where i derive an adaptive controller, and simulate the closed loop performance to confirm that it works. Just out of curiousity, i also experimented with adding measurement noise to the state variables q and $q_{d}$.

<img width="600" height="600" alt="image" src="https://github.com/user-attachments/assets/102d9ed0-7850-456c-aaf6-eefc415fe1e6" />
