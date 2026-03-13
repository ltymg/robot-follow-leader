#ifndef _ENCODERS_H
#define _ENCODERS_H

#define ENCODER_0_A_PIN  7
#define ENCODER_0_B_PIN  23
#define ENCODER_1_A_PIN  26
//#define ENCODER_1_B_PIN Non-standard pin!


// Volatile Global variables used by Encoder ISR.
volatile long count_eRight; // used by encoder to count the rotation
volatile byte state_eRight;
volatile long count_eLeft;
volatile byte state_eLeft;




ISR( INT6_vect ) {

  boolean eRight_B = digitalRead( ENCODER_0_B_PIN ); // normal B state
  boolean eRight_A = digitalRead( ENCODER_0_A_PIN ); // XOR(AB)


  eRight_A = eRight_A ^ eRight_B;


  state_eRight = state_eRight | ( eRight_B  << 3 );
  state_eRight = state_eRight | ( eRight_A  << 2 );


  if ( state_eRight == 0 ) {
    count_eRight = count_eRight;
  } else if ( state_eRight == 1 ) {
    count_eRight--;

  } else if ( state_eRight == 2 ) {
    count_eRight++;

  } else if ( state_eRight == 3 ) {
    count_eRight = count_eRight;

  } else if ( state_eRight == 4 ) {
    count_eRight++;

  } else if ( state_eRight == 5 ) {
    count_eRight = count_eRight;

  } else if ( state_eRight == 6 ) {
    count_eRight = count_eRight;

  } else if ( state_eRight == 7 ) {
    count_eRight--;

  } else if ( state_eRight == 8 ) {
    count_eRight--;

  } else if ( state_eRight == 9 ) {
    count_eRight = count_eRight;

  } else if ( state_eRight == 10 ) {
    count_eRight = count_eRight;

  } else if ( state_eRight == 11 ) {
    count_eRight++;

  } else if ( state_eRight == 12 ) {
    count_eRight = count_eRight;

  } else if ( state_eRight == 13 ) {
    count_eRight++;

  } else if ( state_eRight == 14 ) {
    count_eRight--;

  } else if ( state_eRight == 15 ) {
    count_eRight = count_eRight;

  }

  state_eRight = state_eRight >> 2;

}

ISR( PCINT0_vect ) {

  boolean eLeft_B = PINE & (1 << PINE2);

  boolean eLeft_A = digitalRead( ENCODER_1_A_PIN ); // 26 the same as A8


  eLeft_A = eLeft_A ^ eLeft_B;

  state_eLeft = state_eLeft | ( eLeft_B  << 3 );
  state_eLeft = state_eLeft | ( eLeft_A  << 2 );


  if ( state_eLeft == 0 ) {
    count_eLeft = count_eLeft;
  } else if ( state_eLeft == 1 ) {
    count_eLeft--;

  } else if ( state_eLeft == 2 ) {
    count_eLeft++;

  } else if ( state_eLeft == 3 ) {
    count_eLeft = count_eLeft;

  } else if ( state_eLeft == 4 ) {
    count_eLeft++;

  } else if ( state_eLeft == 5 ) {
    count_eLeft = count_eLeft;

  } else if ( state_eLeft == 6 ) {
    count_eLeft = count_eLeft;

  } else if ( state_eLeft == 7 ) {
    count_eLeft--;

  } else if ( state_eLeft == 8 ) {
    count_eLeft--;

  } else if ( state_eLeft == 9 ) {
    count_eLeft = count_eLeft;

  } else if ( state_eLeft == 10 ) {
    count_eLeft = count_eLeft;

  } else if ( state_eLeft == 11 ) {
    count_eLeft++;

  } else if ( state_eLeft == 12 ) {
    count_eLeft = count_eLeft;

  } else if ( state_eLeft == 13 ) {
    count_eLeft++;

  } else if ( state_eLeft == 14 ) {
    count_eLeft--;

  } else if ( state_eLeft == 15 ) {
    count_eLeft = count_eLeft;

  }

  state_eLeft = state_eLeft >> 2;
}


void setupEncoderRight()
{
  count_eRight = 0;

  pinMode( ENCODER_0_A_PIN, INPUT );
  pinMode( ENCODER_0_B_PIN, INPUT );


  state_eRight = 0;


  boolean eRight_A = digitalRead( ENCODER_0_A_PIN );
  boolean eRight_B = digitalRead( ENCODER_0_B_PIN );
  eRight_A = eRight_A ^ eRight_B;

  state_eRight = state_eRight | ( eRight_B << 1 );
  state_eRight = state_eRight | ( eRight_A << 0 );

  EIMSK = EIMSK & ~(1 << INT6);

 
  EIFR |= ( 1 << INTF6 );

  EIMSK |= ( 1 << INT6 );


}

void setupEncoderLeft()
{

  count_eLeft = 0;
  DDRE = DDRE & ~(1 << DDE6);

  PORTE = PORTE | (1 << PORTE2 );

  pinMode( ENCODER_1_A_PIN, INPUT );
  digitalWrite( ENCODER_1_A_PIN, HIGH );

  state_eLeft = 0;


  boolean eLeft_B = PINE & (1 << PINE2);


  boolean eLeft_A = digitalRead( ENCODER_1_A_PIN ); 


  eLeft_A = eLeft_A ^ eLeft_B;

  state_eLeft = state_eLeft | ( eLeft_B << 1 );
  state_eLeft = state_eLeft | ( eLeft_A << 0 );

  PCICR = PCICR & ~( 1 << PCIE0 );
  PCMSK0 |= (1 << PCINT4);


  PCIFR |= (1 << PCIF0);  // Clear its interrupt flag by writing a 1.

  // Enable
  PCICR |= (1 << PCIE0);
}

#endif
