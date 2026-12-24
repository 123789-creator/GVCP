// Synthetic load regression, not a model fitted to the user's vehicle.
#include <cassert>
#include <cstdio>
#include <cmath>
#include <algorithm>
float constrain_float(float x,float lo,float hi){return std::max(lo,std::min(x,hi));}
#include "Rover/GVSpeedPI.h"
int main() {
    for (float gain : {8.f,20.f,60.f}) {
        GVSpeedPI s;
        float rpm=0, held=0, prev=0;
        for (int k=0;k<6000;k++) {
            const float demand=k<2000 ? 500.f : k<4000 ? 2500.f : 1000.f;
            const float load=(k>=1000 && k<3000)? 6.f : 2.f;
            if(k%5==0)held=roundf(rpm);
            const float a=s.step(demand,held,100,10,k%5==0?50:0,750,.04f,.02f,40)*.1f;
            assert(a>=0 && a<=100 && a-prev<=.401f);
            prev=a;
            rpm=std::max(0.f,rpm+.01f*(gain*(a-load)-.06f*rpm));
            if(k%1000==999){
                if(k==1999 || k==3999 || k==5999)assert(fabsf(rpm-demand)<0.06f*demand);
                printf("gain %.0f t=%ds ref %.0f rpm %.1f Iq %.1f\n",gain,(k+1)/100,demand,rpm,a);
            }
        }
        assert(s.step(0,rpm,100,10,50,750,.04f,.02f,40)==0 && s.integral()==0);
    }
}
