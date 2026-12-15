/**
  ******************************************************************************
  * @file          : app_tof.c
  * @author        : IMG SW Application Team
  * @brief         : This file provides code for the configuration
  *                  of the STMicroelectronics.X-CUBE-TOF1.3.4.3 instances.
  ******************************************************************************
  */

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "app_tof.h"
#include "main.h"
#include <stdio.h>

#include "53l5a1_ranging_sensor.h"
#include "app_tof_pin_conf.h"
#include "stm32l4xx_nucleo.h"

/* Private typedef -----------------------------------------------------------*/

/* Etats pour detecter la direction */
typedef enum {
    ETAT_REPOS,
    ETAT_VENANT_DE_GAUCHE,
    ETAT_VENANT_DE_DROITE
} EtatDirection_t;

/* Private define ------------------------------------------------------------*/
#define TIMING_BUDGET (30U) /* 5 ms < TimingBudget < 100 ms */
#define RANGING_FREQUENCY (15U) /* Ranging frequency Hz */
#define POLLING_PERIOD (1)

/* ==== Parametres du compteur de passages ==== */

/* Marge minimale par defaut sous la reference pour declencher la detection */
#define MARGE_DETECTION_MM    200

/* Marge de securite ajoutee au bruit mesuré pendant la calibration */
#define MARGE_SECURITE_MM     100

/* Marge minimale garantie (meme si le bruit mesure est tres faible) */
#define MARGE_MINIMUM_MM      120

/* Pour la detection directionnelle 4x4 :
 *   - 4 colonnes (indices 0,1,2,3)
 *   - moitie DROITE = colonnes 0,1
 *   - moitie GAUCHE = colonnes 2,3
 */
#define ZONES_PAR_COLONNE_4x4   4    /* 4 lignes x 4 colonnes */
#define COLONNES_MOITIE         2    /* 2 colonnes par moitie */

/* Private variables ---------------------------------------------------------*/
static RANGING_SENSOR_Capabilities_t Cap;
static RANGING_SENSOR_ProfileConfig_t Profile;
static RANGING_SENSOR_Result_t Result;

/* Compteur global du nombre de passages (gauche->droite = +1, droite->gauche = -1) */
static int32_t compteur_passages = 0;

/* Statistiques separees par direction */
static uint32_t passages_gauche_vers_droite = 0;
static uint32_t passages_droite_vers_gauche = 0;

/* Distance moyenne du fond en mm, calibree par le bouton bleu */
static uint16_t distance_reference = 2000;

/* Marge dynamique calculée a la calibration */
static uint16_t marge_dynamique = MARGE_DETECTION_MM;

/* Derniere distance moyenne vue (pour affichage / debug) */
static uint16_t derniere_distance_moyenne = 0;

/* Etat actuel  */
static EtatDirection_t etat_direction = ETAT_REPOS;

static int32_t status = 0;
static volatile uint8_t PushButtonDetected = 0;
volatile uint8_t ToF_EventDetected = 0;

/* Private function prototypes -----------------------------------------------*/
static void MX_53L5A1_SimpleRanging_Init(void);
static void MX_53L5A1_SimpleRanging_Process(void);
static void print_result(RANGING_SENSOR_Result_t *Result);
static void toggle_signal_and_ambient(void);
static void clear_screen(void);
static void display_commands_banner(void);
static void handle_cmd(uint8_t cmd);
static uint8_t get_key(void);
static uint32_t com_has_data(void);

static void detecter_passage(RANGING_SENSOR_Result_t *Resultat);
static void calibrer_distance(RANGING_SENSOR_Result_t *Resultat);
static const char* nom_etat(EtatDirection_t e);

void MX_TOF_Init(void)
{
  MX_53L5A1_SimpleRanging_Init();
}

/*
 * LM background task
 */
void MX_TOF_Process(void)
{
  MX_53L5A1_SimpleRanging_Process();
}

static void MX_53L5A1_SimpleRanging_Init(void)
{
  /* Initialize Virtual COM Port */
  BSP_COM_Init(COM1);

  /* Configuration manuelle du bouton bleu B1 sur PC13 */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitButton = {0};
  GPIO_InitButton.Pin = GPIO_PIN_13;
  GPIO_InitButton.Mode = GPIO_MODE_INPUT;
  GPIO_InitButton.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitButton);

  /* Sensor reset */
  HAL_GPIO_WritePin(VL53L5A1_PWR_EN_C_PORT, VL53L5A1_PWR_EN_C_PIN, GPIO_PIN_RESET);
  HAL_Delay(2);
  HAL_GPIO_WritePin(VL53L5A1_PWR_EN_C_PORT, VL53L5A1_PWR_EN_C_PIN, GPIO_PIN_SET);
  HAL_Delay(2);
  HAL_GPIO_WritePin(VL53L5A1_LPn_C_PORT, VL53L5A1_LPn_C_PIN, GPIO_PIN_RESET);
  HAL_Delay(2);
  HAL_GPIO_WritePin(VL53L5A1_LPn_C_PORT, VL53L5A1_LPn_C_PIN, GPIO_PIN_SET);
  HAL_Delay(2);

  printf("\033[2H\033[2J");
  printf("=== DEMO COMPTEUR DIRECTIONNEL ===\r\n");
  printf("Sensor initialization...\r\n");

  status = VL53L5A1_RANGING_SENSOR_Init(VL53L5A1_DEV_CENTER);

  if (status != BSP_ERROR_NONE)
  {
    printf("VL53L5A1_RANGING_SENSOR_Init failed\r\n");
    while (1);
  }
}

static void MX_53L5A1_SimpleRanging_Process(void)
{
  uint32_t Id;

  VL53L5A1_RANGING_SENSOR_ReadID(VL53L5A1_DEV_CENTER, &Id);
  VL53L5A1_RANGING_SENSOR_GetCapabilities(VL53L5A1_DEV_CENTER, &Cap);

  Profile.RangingProfile = RS_PROFILE_4x4_CONTINUOUS;
  Profile.TimingBudget = TIMING_BUDGET;
  Profile.Frequency = RANGING_FREQUENCY;
  Profile.EnableAmbient = 0;
  Profile.EnableSignal = 0;

  VL53L5A1_RANGING_SENSOR_ConfigProfile(VL53L5A1_DEV_CENTER, &Profile);

  status = VL53L5A1_RANGING_SENSOR_Start(VL53L5A1_DEV_CENTER, RS_MODE_BLOCKING_CONTINUOUS);

  if (status != BSP_ERROR_NONE)
  {
    printf("VL53L5A1_RANGING_SENSOR_Start failed\r\n");
    while (1);
  }

  while (1)
  {
    /* polling mode */
    status = VL53L5A1_RANGING_SENSOR_GetDistance(VL53L5A1_DEV_CENTER, &Result);

    if (status == BSP_ERROR_NONE)
    {
      print_result(&Result);
      detecter_passage(&Result);

      /* Lecture directe du bouton bleu B1 (PC13) : appui = niveau bas */
      if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
      {
        calibrer_distance(&Result);
        HAL_Delay(300);
      }
    }

    if (com_has_data())
    {
      handle_cmd(get_key());
    }

    HAL_Delay(POLLING_PERIOD);
  }
}

/* ============================================================================
 * Calibration de la distance de reference par appui sur le bouton bleu B1
 *
 * On collecte 30 mesures sur ~1 seconde, on calcule la moyenne globale
 * (= distance de reference) et le bruit (= max - min des moyennes par frame).
 * La marge dynamique = bruit + marge de securite, ce qui adapte la sensibilite
 * au capteur et a son environnement.
 * ============================================================================
 */
static void calibrer_distance(RANGING_SENSOR_Result_t *Resultat)
{
    const uint8_t NB_MESURES = 30;
    const uint8_t DELAI_MS   = 30;

    uint32_t somme_globale = 0;
    uint16_t moyenne_min   = 9999;
    uint16_t moyenne_max   = 0;
    uint8_t  mesures_valides = 0;

    printf("\r\n>>> Calibration en cours... <<<\r\n");

    for (uint8_t m = 0; m < NB_MESURES; m++)
    {
        if (VL53L5A1_RANGING_SENSOR_GetDistance(VL53L5A1_DEV_CENTER, Resultat) != BSP_ERROR_NONE)
        {
            HAL_Delay(DELAI_MS);
            continue;
        }

        uint32_t somme_frame = 0;
        uint8_t  nb_zones    = 0;

        for (uint8_t i = 0; i < Resultat->NumberOfZones; i++)
        {
            if (Resultat->ZoneResult[i].NumberOfTargets > 0 &&
                Resultat->ZoneResult[i].Status[0] == 0)
            {
                somme_frame += Resultat->ZoneResult[i].Distance[0];
                nb_zones++;
            }
        }

        if (nb_zones >= 4)
        {
            uint16_t moyenne_frame = (uint16_t)(somme_frame / nb_zones);

            if (moyenne_frame < moyenne_min) moyenne_min = moyenne_frame;
            if (moyenne_frame > moyenne_max) moyenne_max = moyenne_frame;

            somme_globale += moyenne_frame;
            mesures_valides++;
        }

        HAL_Delay(DELAI_MS);
    }

    if (mesures_valides >= 10)
    {
        distance_reference = (uint16_t)(somme_globale / mesures_valides);

        uint16_t bruit_mesure = moyenne_max - moyenne_min;
        marge_dynamique = bruit_mesure + MARGE_SECURITE_MM;

        if (marge_dynamique < MARGE_MINIMUM_MM)
        {
            marge_dynamique = MARGE_MINIMUM_MM;
        }

        printf(">>> Calibration OK : ref=%u mm, bruit=%u mm, marge=%u mm <<<\r\n",
               distance_reference, bruit_mesure, marge_dynamique);

        /* Attendre que l utilisateur relache le bouton bleu */
        HAL_Delay(1500);

        /* Vider les frames polluees par la presence de la main */
        for (uint8_t i = 0; i < 5; i++)
        {
            VL53L5A1_RANGING_SENSOR_GetDistance(VL53L5A1_DEV_CENTER, Resultat);
            HAL_Delay(100);
        }

        /* Reset complet de l etat et des compteurs */
        compteur_passages = 0;
        passages_gauche_vers_droite = 0;
        passages_droite_vers_gauche = 0;
        etat_direction = ETAT_REPOS;
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    }
    else
    {
        printf(">>> Calibration ECHOUEE (pas assez de mesures valides) <<<\r\n");
        HAL_Delay(1500);
    }
}

/* ============================================================================
 * Detection directionnelle d un passage
 *
 * La grille 4x4 est divisee en deux moities GAUCHE et DROITE. On calcule
 * la moyenne des zones valides separement pour chaque moitie, puis une
 * machine a etats determine le sens du passage selon l ordre dans lequel
 * les detections apparaissent :
 *
 *   - Gauche -> Droite : compteur +1
 *   - Droite -> Gauche : compteur -1
 *
 * Si quelqu un entre puis ressort du meme cote sans traverser, le passage
 * est annule (retour a REPOS sans modifier le compteur).
 * ============================================================================
 */
static void detecter_passage(RANGING_SENSOR_Result_t *Resultat)
{
    static uint8_t vu_a_gauche = 0;
    static uint8_t vu_a_droite = 0;
    static uint8_t frames_sans_detection = 0;

    uint32_t somme_gauche = 0, somme_droite = 0;
    uint8_t  nb_gauche = 0,    nb_droite = 0;

    for (uint8_t i = 0; i < Resultat->NumberOfZones; i++)
    {
        if (Resultat->ZoneResult[i].NumberOfTargets > 0 &&
            Resultat->ZoneResult[i].Status[0] == 0)
        {
            uint16_t d = (uint16_t)Resultat->ZoneResult[i].Distance[0];
            uint8_t  colonne = i % ZONES_PAR_COLONNE_4x4;

            if (colonne >= COLONNES_MOITIE)
            {
                somme_gauche += d;
                nb_gauche++;
            }
            else
            {
                somme_droite += d;
                nb_droite++;
            }
        }
    }

    uint16_t moyenne_gauche = (nb_gauche > 0) ? (uint16_t)(somme_gauche / nb_gauche) : 9999;
    uint16_t moyenne_droite = (nb_droite > 0) ? (uint16_t)(somme_droite / nb_droite) : 9999;

    if (nb_gauche + nb_droite > 0)
    {
        derniere_distance_moyenne =
            (uint16_t)((somme_gauche + somme_droite) / (nb_gauche + nb_droite));
    }

    uint16_t seuil = (distance_reference > marge_dynamique)
                     ? (distance_reference - marge_dynamique) : 0;

    uint8_t detection_gauche = (nb_gauche >= 2 && moyenne_gauche < seuil) ? 1 : 0;
    uint8_t detection_droite = (nb_droite >= 2 && moyenne_droite < seuil) ? 1 : 0;

    /* === Mise a jour des variables de passage === */
    if (detection_gauche) vu_a_gauche = 1;
    if (detection_droite) vu_a_droite = 1;

    /* Allumer la LED tant qu une detection est active */
    if (detection_gauche || detection_droite)
    {
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
        frames_sans_detection = 0;

        /* Mise a jour de l etat (juste pour affichage / debug) */
        if (vu_a_gauche && !vu_a_droite)
        {
            etat_direction = ETAT_VENANT_DE_GAUCHE;
        }
        else if (vu_a_droite && !vu_a_gauche)
        {
            etat_direction = ETAT_VENANT_DE_DROITE;
        }
    }
    else
    {
        /* Aucune detection cette frame */
        frames_sans_detection++;

        /* Apres 3 frames consecutives sans rien voir, on conclut le passage */
        if (frames_sans_detection >= 3)
        {
            HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

            /* Verdict du passage : il faut avoir vu LES DEUX COTES */
            if (vu_a_gauche && vu_a_droite)
            {
                /* Le sens depend de qui a ete vu en premier (etat actuel) */
                if (etat_direction == ETAT_VENANT_DE_GAUCHE)
                {
                    compteur_passages++;
                    passages_gauche_vers_droite++;
                }
                else if (etat_direction == ETAT_VENANT_DE_DROITE)
                {
                    compteur_passages--;
                    passages_droite_vers_gauche++;
                }
            }
            /* Si on n a vu qu un seul cote, c est juste une approche, on ignore */

            /* Reset pour la prochaine detection */
            vu_a_gauche = 0;
            vu_a_droite = 0;
            etat_direction = ETAT_REPOS;
            frames_sans_detection = 0;
        }
    }
}

/* Renvoie le nom textuel d un etat (pour affichage) */
static const char* nom_etat(EtatDirection_t e)
{
    switch (e)
    {
        case ETAT_REPOS:             return "REPOS              ";
        case ETAT_VENANT_DE_GAUCHE:  return "VENANT DE GAUCHE   ";
        case ETAT_VENANT_DE_DROITE:  return "VENANT DE DROITE   ";
        default:                     return "???                ";
    }
}

static void print_result(RANGING_SENSOR_Result_t *Result)
{
  int8_t i;
  int8_t j;
  int8_t k;
  int8_t l;
  uint8_t zones_per_line;

  zones_per_line = ((Profile.RangingProfile == RS_PROFILE_8x8_AUTONOMOUS) ||
                    (Profile.RangingProfile == RS_PROFILE_8x8_CONTINUOUS)) ? 8 : 4;

  display_commands_banner();

  printf("Cell Format :\r\n");
  for (l = 0; l < RANGING_SENSOR_NB_TARGET_PER_ZONE; l++)
  {
    printf(" \033[38;5;10m%20s\033[0m : %20s\r\n", "Distance [mm]", "Status");
    if ((Profile.EnableAmbient != 0) || (Profile.EnableSignal != 0))
    {
      printf(" %20s : %20s\r\n", "Signal [kcps/spad]", "Ambient [kcps/spad]");
    }
  }

  printf("\r\n\r\n");

  for (j = 0; j < Result->NumberOfZones; j += zones_per_line)
  {
    for (i = 0; i < zones_per_line; i++)
    {
      printf(" -----------------");
    }
    printf("\r\n");

    for (i = 0; i < zones_per_line; i++)
    {
      printf("|                 ");
    }
    printf("|\r\n");

    for (l = 0; l < RANGING_SENSOR_NB_TARGET_PER_ZONE; l++)
    {
      for (k = (zones_per_line - 1); k >= 0; k--)
      {
        if (Result->ZoneResult[j + k].NumberOfTargets > 0)
          printf("| \033[38;5;10m%5ld\033[0m  :  %5ld ",
                 (long)Result->ZoneResult[j + k].Distance[l],
                 (long)Result->ZoneResult[j + k].Status[l]);
        else
          printf("| %5s  :  %5s ", "X", "X");
      }
      printf("|\r\n");

      if ((Profile.EnableAmbient != 0) || (Profile.EnableSignal != 0))
      {
        for (k = (zones_per_line - 1); k >= 0; k--)
        {
          if (Result->ZoneResult[j + k].NumberOfTargets > 0)
          {
            if (Profile.EnableSignal != 0)
            {
              printf("| %5ld  :  ", (long)Result->ZoneResult[j + k].Signal[l]);
            }
            else
              printf("| %5s  :  ", "X");

            if (Profile.EnableAmbient != 0)
            {
              printf("%5ld ", (long)Result->ZoneResult[j + k].Ambient[l]);
            }
            else
              printf("%5s ", "X");
          }
          else
            printf("| %5s  :  %5s ", "X", "X");
        }
        printf("|\r\n");
      }
    }
  }

  for (i = 0; i < zones_per_line; i++)
  {
    printf(" -----------------");
  }
  printf("\r\n");
}

static void toggle_signal_and_ambient(void)
{
  VL53L5A1_RANGING_SENSOR_Stop(VL53L5A1_DEV_CENTER);

  Profile.EnableAmbient = (Profile.EnableAmbient) ? 0U : 1U;
  Profile.EnableSignal = (Profile.EnableSignal) ? 0U : 1U;

  VL53L5A1_RANGING_SENSOR_ConfigProfile(VL53L5A1_DEV_CENTER, &Profile);
  VL53L5A1_RANGING_SENSOR_Start(VL53L5A1_DEV_CENTER, RS_MODE_BLOCKING_CONTINUOUS);
}

static void clear_screen(void)
{
  printf("%c[2J", 27);
}

static void display_commands_banner(void)
{
  /* repositionne le curseur en haut, sans effacer (evite le clignotement) */
  printf("\033[H");

  printf("=== MA DEMO COMPTEUR DIRECTIONNEL ===\r\n");
  printf("--------------------------------------\r\n\r\n");

  printf("  >>> COMPTEUR PASSAGES : %ld <<<\r\n", (long)compteur_passages);
  printf("    Gauche -> Droite : %lu  (compte +1)\r\n",
         (unsigned long)passages_gauche_vers_droite);
  printf("    Droite -> Gauche : %lu  (compte -1)\r\n",
         (unsigned long)passages_droite_vers_gauche);
  printf("    Etat machine     : %s\r\n", nom_etat(etat_direction));
  printf("\r\n");
  printf("  Distance reference   : %u mm \r\n", distance_reference);
  printf("  Marge dynamique      : %u mm \r\n", marge_dynamique);
  printf("  Distance moyenne vue : %u mm \r\n", derniere_distance_moyenne);
  printf("  Bouton bleu B1 (PC13): %s\r\n\r\n",
         (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET) ? "APPUYE " : "relache");

  printf("Use the following keys to control application\r\n");
  printf(" 's' : signal/ambient    'c' : clear\r\n");
  printf("\r\n");
}

static void handle_cmd(uint8_t cmd)
{
  switch (cmd)
  {
    case 's':
      toggle_signal_and_ambient();
      clear_screen();
      break;

    case 'c':
      clear_screen();
      break;

    default:
      break;
  }
}

static uint8_t get_key(void)
{
  uint8_t cmd = 0;
  HAL_UART_Receive(&hcom_uart[COM1], &cmd, 1, HAL_MAX_DELAY);
  return cmd;
}

static uint32_t com_has_data(void)
{
  return __HAL_UART_GET_FLAG(&hcom_uart[COM1], UART_FLAG_RXNE);
}

void BSP_PB_Callback(Button_TypeDef Button)
{
  PushButtonDetected = 1;
}

#ifdef __cplusplus
}
#endif






