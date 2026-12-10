/* Copy to firmware/secrets.h (gitignored) and fill in. Never commit secrets.h. */
#ifndef FW_SECRETS_H
#define FW_SECRETS_H

/* Up to 4 networks, tried in this order (the last one that worked is tried first after a dropout). */
#define WIFI_NETWORKS {                                   \
    {"first-network-name", "first-network-password"},     \
    {"second-network-name", "second-network-password"},   \
}
/* CYW43_COUNTRY_xxx from cyw43_country.h. WORLDWIDE works everywhere but may not use channels 12-13. */
#define WIFI_COUNTRY CYW43_COUNTRY_WORLDWIDE

#endif
