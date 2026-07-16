#include <msp430.h>

#define LCD_ADDR 0x27 // (veya 0x3F)

// =================================================================
// --- AYARLAR PANELİ (EŞİK DEĞERLERİ) ---
#define IDEAL_SICAKLIK_MIN 220  
#define IDEAL_SICAKLIK_MAX 270  
#define IDEAL_NEM_MIN      400  
#define IDEAL_NEM_MAX      600  
#define SES_GURULTU_ESIGI  900  // Senin kalibrasyonuna göre 300 yapıldı
#define ISIK_KARANLIK_ESIGI 200 
#define ISIK_PARLAK_ESIGI   820 
// =================================================================

// --- BEKLEME ODASI (RING BUFFER) ---
#define BUFFER_SIZE 32
volatile char rx_buffer[BUFFER_SIZE];
volatile int rx_yazma_sirasi = 0; 
volatile int rx_okuma_sirasi = 0; 

// --- DONANIMSAL ZAMANLAYICI (TIMER_A) ---
volatile int zaman_doldu = 1; 
volatile int timer_sayac = 0;

// --- DHT22 TANIMLAMALARI ---
#define DHT_PIN BIT0
#define DHT_DIR P2DIR
#define DHT_OUT P2OUT
#define DHT_IN  P2IN
int sicaklik_degeri = 0;
int nem_degeri = 0;

// --- KONFOR ALGORİTMASI DEĞİŞKENLERİ ---
int konfor_skoru = 100;
char* aktif_oneriler[4];    
int toplam_oneri_sayisi = 0;
int ekrandaki_oneri_sirasi = 0;

// --- EKRAN KİLİDİ DEĞİŞKENLERİ (UX SENKRONİZASYONU İÇİN) ---
int kilitli_ldr = 0;
int kilitli_ses = 0;

// --- I2C VE LCD FONKSİYONLARI ---
void I2C_Init(void) {
    P1SEL |= BIT6 + BIT7; P1SEL2 |= BIT6 + BIT7;
    UCB0CTL1 |= UCSWRST;
    UCB0CTL0 = UCMST + UCMODE_3 + UCSYNC;
    UCB0CTL1 = UCSSEL_2 + UCSWRST;
    UCB0BR0 = 10; UCB0BR1 = 0;
    UCB0I2CSA = LCD_ADDR; UCB0CTL1 &= ~UCSWRST;
}
void I2C_Write(unsigned char data) {
    while (UCB0CTL1 & UCTXSTP); UCB0CTL1 |= UCTR + UCTXSTT;
    while (!(IFG2 & UCB0TXIFG)); UCB0TXBUF = data;
    while (!(IFG2 & UCB0TXIFG)); UCB0CTL1 |= UCTXSTP;
    while (UCB0CTL1 & UCTXSTP); __delay_cycles(5000);
}
void LCD_Write_Nibble(unsigned char nibble, unsigned char rs) {
    unsigned char data = nibble | rs | 0x08;
    I2C_Write(data | 0x04); I2C_Write(data & ~0x04);
}
void LCD_Send(unsigned char value, unsigned char rs) {
    LCD_Write_Nibble(value & 0xF0, rs); LCD_Write_Nibble((value << 4) & 0xF0, rs);
}
void LCD_Init(void) {
    __delay_cycles(50000);
    LCD_Send(0x33, 0); LCD_Send(0x32, 0);
    LCD_Send(0x28, 0); LCD_Send(0x0C, 0); LCD_Send(0x01, 0);
    __delay_cycles(20000);
}
void LCD_Print(char *str) {
    while (*str) LCD_Send(*str++, 1);
}
void LCD_Print_Num(int num) {
    char buf[6]; int i = 0;
    if (num == 0) { LCD_Send('0', 1); return; }
    while (num > 0) { buf[i++] = (num % 10) + '0'; num /= 10; }
    while (i > 0) LCD_Send(buf[--i], 1);
}
void LCD_Print_Float(int val) {
    LCD_Print_Num(val / 10); LCD_Send('.', 1); LCD_Print_Num(val % 10);
}

// --- UART (BLUETOOTH) FONKSİYONLARI ---
void UART_Init(void) {
    P1SEL |= BIT1 + BIT2; P1SEL2 |= BIT1 + BIT2;
    UCA0CTL1 |= UCSSEL_2;                     
    UCA0BR0 = 104; UCA0BR1 = 0; UCA0MCTL = UCBRS0;                        
    UCA0CTL1 &= ~UCSWRST; IE2 |= UCA0RXIE;                          
}
void UART_SendChar(char c) {
    while (!(IFG2 & UCA0TXIFG)); 
    UCA0TXBUF = c;
}
void UART_Print(char *str) {
    while(*str) UART_SendChar(*str++);
}
void UART_Print_Num(int num) {
    char buf[6]; int i = 0;
    if (num == 0) { UART_SendChar('0'); return; }
    while (num > 0) { buf[i++] = (num % 10) + '0'; num /= 10; }
    while (i > 0) UART_SendChar(buf[--i]);
}
void UART_Print_Float(int val) {
    UART_Print_Num(val / 10); UART_SendChar('.'); UART_Print_Num(val % 10);
}

#pragma vector=USCIAB0RX_VECTOR
__interrupt void USCI0RX_ISR(void) {
    rx_buffer[rx_yazma_sirasi] = UCA0RXBUF;                         
    rx_yazma_sirasi = (rx_yazma_sirasi + 1) % BUFFER_SIZE;          
}

// --- TIMER_A DONANIM YAPILANDIRMASI ---
void TimerA_Init(void) {
    TA0CCR0 = 62500;                 
    TA0CCTL0 = CCIE;                 
    TA0CTL = TASSEL_2 + ID_3 + MC_1; 
}

#pragma vector=TIMER0_A0_VECTOR
__interrupt void Timer_A0_ISR(void) {
    timer_sayac++;
    if(timer_sayac >= 4) { 
        zaman_doldu = 1;   
        timer_sayac = 0;
    }
}

// --- ADC (LDR İÇİN NORMAL OKUMA) ---
void ADC_Init(void) {
    ADC10CTL0 = SREF_0 | ADC10SHT_2 | ADC10ON; 
    ADC10AE0 |= BIT3 | BIT4; 
}
int ADC_Read_Channel(unsigned int channel) {
    ADC10CTL0 &= ~ENC; 
    ADC10CTL1 = channel | SHS_0 | ADC10DIV_0 | ADC10SSEL_0 | CONSEQ_0;
    
    // Crosstalk temizliği
    ADC10CTL0 |= ENC | ADC10SC;    
    while (ADC10CTL1 & ADC10BUSY); 
    int cop_veri = ADC10MEM;       

    ADC10CTL0 |= ENC | ADC10SC;    
    while (ADC10CTL1 & ADC10BUSY); 
    return ADC10MEM;               
}

// --- ADC (MİKROFON İÇİN HIZLI TARAMA - BURST READ) ---
int Get_Mic_Level(void) {
    unsigned int signalMax = 0; unsigned int signalMin = 1023;
    unsigned int sample; int i;
    
    // Kanalı 4 olarak kilitle ve ilk çöpü at
    ADC10CTL0 &= ~ENC; 
    ADC10CTL1 = INCH_4 | SHS_0 | ADC10DIV_0 | ADC10SSEL_0 | CONSEQ_0;
    ADC10CTL0 |= ENC | ADC10SC;    
    while (ADC10CTL1 & ADC10BUSY); 
    sample = ADC10MEM; 

    // Kayıp sesleri yakalamak için hızla 3000 örnek al
    for(i = 0; i < 3000; i++) {
        ADC10CTL0 |= ENC | ADC10SC;    
        while (ADC10CTL1 & ADC10BUSY); 
        sample = ADC10MEM;
        
        if(sample > signalMax) signalMax = sample;
        if(sample < signalMin) signalMin = sample;
    }
    return (signalMax - signalMin); 
}

// --- DHT22 FONKSİYONU ---
int Read_DHT22(void) {
    int i, j; unsigned char data[5] = {0,0,0,0,0};
    DHT_DIR |= DHT_PIN; DHT_OUT &= ~DHT_PIN; __delay_cycles(20000); 
    DHT_OUT |= DHT_PIN; __delay_cycles(30); DHT_DIR &= ~DHT_PIN;   
    
    /* DONMAYI ENGELLEMEK İÇİN DHT22 DÖNGÜSÜNDEN ÇIKIŞ ŞARTI EKLENDİ */
    long timeout = 0;
    while(DHT_IN & DHT_PIN) { if (++timeout > 1000) return 0; } 
    timeout = 0; while(!(DHT_IN & DHT_PIN)) { if (++timeout > 1000) return 0; } 
    timeout = 0; while(DHT_IN & DHT_PIN) { if (++timeout > 1000) return 0; }    
    
    for(i=0; i<5; i++) {
        for(j=0; j<8; j++) {
            timeout = 0; while(!(DHT_IN & DHT_PIN)) { if (++timeout > 1000) return 0; } __delay_cycles(30);         
            if(DHT_IN & DHT_PIN) {
                data[i] |= (1 << (7-j)); 
                timeout = 0; while(DHT_IN & DHT_PIN) { if (++timeout > 1000) return 0; } 
            }
        }
    }
    if(data[4] == ((data[0] + data[1] + data[2] + data[3]) & 0xFF)) {
        nem_degeri = (data[0] << 8) | data[1];
        sicaklik_degeri = (data[2] << 8) | data[3];
        return 1; 
    }
    return 0; 
}

// --- KONFOR VE STRES ANALİZ ALGORİTMASI ---
void Konfor_Analizi_Yap(int s, int n, int i, int g) {
    konfor_skoru = 100; 
    toplam_oneri_sayisi = 0; 

    if (s > IDEAL_SICAKLIK_MAX) { konfor_skoru -= 25; aktif_oneriler[toplam_oneri_sayisi++] = "Oneri: Klima Ac "; } 
    else if (s < IDEAL_SICAKLIK_MIN) { konfor_skoru -= 25; aktif_oneriler[toplam_oneri_sayisi++] = "Oneri: Isitici  "; }

    if (g > SES_GURULTU_ESIGI) { konfor_skoru -= 20; aktif_oneriler[toplam_oneri_sayisi++] = "Oneri: Sesi Kis "; }

    if (n > IDEAL_NEM_MAX) { konfor_skoru -= 15; aktif_oneriler[toplam_oneri_sayisi++] = "Oneri:Havalandir"; } 
    else if (n < IDEAL_NEM_MIN) { konfor_skoru -= 15; aktif_oneriler[toplam_oneri_sayisi++] = "Oneri:Nemlendir "; }

    if (i > ISIK_PARLAK_ESIGI) { konfor_skoru -= 10; aktif_oneriler[toplam_oneri_sayisi++] = "Oneri: Isigi Kis"; } 
    else if (i < ISIK_KARANLIK_ESIGI) { konfor_skoru -= 10; aktif_oneriler[toplam_oneri_sayisi++] = "Oneri: Isik Ac  "; }

    if (konfor_skoru < 0) konfor_skoru = 0;
    if (toplam_oneri_sayisi == 0) { aktif_oneriler[toplam_oneri_sayisi++] = "Durum: Harika   "; }
}

// --- ANA PROGRAM ---
int main(void) {
    WDTCTL = WDTPW | WDTHOLD;   
    BCSCTL1 = CALBC1_1MHZ;      
    DCOCTL = CALDCO_1MHZ;

    I2C_Init();                 
    LCD_Init();                 
    UART_Init();                
    ADC_Init(); 
    TimerA_Init(); 

    LCD_Send(0x80, 0);          
    LCD_Print("Sistem Basliyor");

    __bis_SR_register(GIE); 

    int imlec_pozisyonu = 0;
    int ekran_temizlenecek = 0;
    int ekran_sayfasi = 0; 

    while(1) {
        
        // 1. BLUETOOTH DİNLEME 
        if (rx_okuma_sirasi != rx_yazma_sirasi) {
            char siradaki_harf = rx_buffer[rx_okuma_sirasi];        
            rx_okuma_sirasi = (rx_okuma_sirasi + 1) % BUFFER_SIZE;  
            
            if (siradaki_harf == '\n' || siradaki_harf == '\r') {
                ekran_temizlenecek = 1; continue;               
            }
            if (ekran_temizlenecek == 1 || imlec_pozisyonu >= 16) {
                LCD_Send(0xC0, 0); LCD_Print("                "); 
                LCD_Send(0xC0, 0); imlec_pozisyonu = 0; ekran_temizlenecek = 0;        
            }
            LCD_Send(siradaki_harf, 1);   
            imlec_pozisyonu++;
        }

        // 2. SENKRONİZE EKRAN YÖNETİMİ
        if (zaman_doldu == 1) { 
            zaman_doldu = 0; 
            
            if (ekran_sayfasi == 0) {
                
                // ---- KİLİTLENMEYİ ÖNLEYEN DEĞİŞİKLİK BURADA ----
                // DHT22 bozuksa veya kablosu kopuksa bile ekran çalışmaya devam edecek.
                if (Read_DHT22() == 0) {
                    // Eğer DHT22 okunamazsa, sistemin kilitlenmemesi için sahte değerler atıyoruz.
                    sicaklik_degeri = 250; // 25.0 C (Geçici Sahte Değer)
                    nem_degeri = 500;      // %50.0 (Geçici Sahte Değer)
                }
                
                kilitli_ldr = ADC_Read_Channel(INCH_3);
                kilitli_ses = Get_Mic_Level();

                // Hesaplamayı yap ve hafızaya al
                Konfor_Analizi_Yap(sicaklik_degeri, nem_degeri, kilitli_ldr, kilitli_ses);

                // Sayfa 1: Sensör Verileri
                LCD_Send(0x80, 0);
                LCD_Print("S:"); LCD_Print_Float(sicaklik_degeri); LCD_Print("C ");
                LCD_Print("N:%"); LCD_Print_Float(nem_degeri); LCD_Print("  ");
                
                LCD_Send(0xC0, 0);
                LCD_Print("I:"); LCD_Print_Num(kilitli_ldr); LCD_Print(" ");
                LCD_Print("Ses:"); LCD_Print_Num(kilitli_ses); 
                LCD_Print("        "); 
                
                ekran_sayfasi = 1; 
                ekrandaki_oneri_sirasi = 0; 
                
                // Bilgisayara da sadece okuma yapıldığı an gönder
                UART_Print("Sicaklik: "); UART_Print_Float(sicaklik_degeri);
                UART_Print(" C | Nem: %"); UART_Print_Float(nem_degeri);
                UART_Print(" | Isik: "); UART_Print_Num(kilitli_ldr);
                UART_Print(" | Ses: "); UART_Print_Num(kilitli_ses);
                UART_Print(" | Skor: %"); UART_Print_Num(konfor_skoru);
                UART_Print("\r\n"); 
                
            } 
            else {
                // SENSÖR OKUMA YOK! SADECE HAFIZADAKİ KİLİTLİ SKORU GÖSTER
                LCD_Send(0x80, 0);
                LCD_Print("Konfor:%"); LCD_Print_Num(konfor_skoru); LCD_Print("     "); 
                LCD_Send(0xC0, 0);
                LCD_Print(aktif_oneriler[ekrandaki_oneri_sirasi]);
                
                ekrandaki_oneri_sirasi++; 
                if (ekrandaki_oneri_sirasi >= toplam_oneri_sayisi) {
                    ekran_sayfasi = 0; 
                }
            }
            
            imlec_pozisyonu = 0;
            ekran_temizlenecek = 1;
        }
    }
}