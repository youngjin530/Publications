/* CSL/c9-2.c      Fourth-Order Runge-Kutta Scheme
 *                     (See Example 9.8) */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#define TRUE 1
/*            time : t
              h : time step interval
              k1, k2, k3, and k4 : k1, k2, k3 and k4
              t_new and t_old : t for the new point and old point, resp. 
              y : solution                                              
              nstep_pr : number of steps in one printing t_pr
              t_pr : time interval of printing output              */
main()   
{
int nstep_pr, j, j_, k;
float _f0, h, hh, k1, k2, k3, k4, t_old, t_limit, 
                                           t_mid, t_new, t_pr, y, ya, yn;
double fun();
   printf( "\n CSL/C9-2  Fourth-Order Runge-Kutta Scheme \n" );
   while(TRUE){     
      printf( "Interval of t for printing ?\n" );    scanf( "%f", &t_pr );
      printf( "Number of steps in one printing interval?\n" );
      scanf( "%d", &nstep_pr );
      printf( "Maximum t?\n" );          scanf( "%f", &t_limit );
      y = 0;    /*  Setting the initial value of the solution  */
      h = t_pr/nstep_pr;
      printf( "h=%g \n", h );
      t_new = 0;                      /* Time is initialized. */
      hh = h/2;
      printf( "--------------------------------------\n" );
      printf( "       t                y\n" );
      printf( "--------------------------------------\n" );
      printf( "  %12.5f      %15.6e \n", t_new, y );
      do{
         for( j = 1; j <= nstep_pr; j++ ){   
            t_old = t_new;
            t_new = t_new + h;
            yn = y;
            t_mid = t_old + hh;
            yn = y;         k1 = h*fun( yn, t_old );
            ya = yn + k1/2; k2 = h*fun( ya, t_mid );
            ya = yn + k2/2; k3 = h*fun( ya, t_mid );
            ya = yn + k3  ; k4 = h*fun( ya, t_new );
            y = yn + (k1 + k2*2 + k3*2 + k4)/6;
         }    
         printf( "  %12.5f      %15.6e \n", t_new, y );
      } while( t_new <= t_limit ); 
      printf( "--------------------------------------\n" );
      printf( " Maximum t limit exceeded \n" );
      printf( "Type 1 to continue, or 0 to stop.\n" );
      scanf( "%d", &k ); 
      if( k != 1 )  exit(0);
   }
}    
         
double fun(y, t)
float y, t;
{
float fun_v;
   fun_v = t*y +1;     /* Definition of f(y,t)   */
   return( fun_v );
}
