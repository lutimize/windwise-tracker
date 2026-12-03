# Weather data

`pvgis_tmy_busan.csv` is a typical meteorological year (TMY) for Busan, Republic of Korea
(35.18 N, 129.08 E, 27 m), downloaded unchanged from the PVGIS API of the European
Commission Joint Research Centre:

    https://re.jrc.ec.europa.eu/api/v5_3/tmy?lat=35.18&lon=129.08&outputformat=csv

Columns used: G(h) global horizontal, Gb(n) direct normal, Gd(h) diffuse horizontal
irradiance [W/m^2], T2m air temperature [C], WS10m 10 m wind speed [m/s]. Timestamps
are UTC; the file states an irradiance time offset of 0.5 h, so each hourly value is
treated as the average of that clock hour.

Source: Photovoltaic Geographical Information System (PVGIS) of the European Commission
Joint Research Centre, https://joint-research-centre.ec.europa.eu/photovoltaic-geographical-information-system-pvgis
(PVGIS (c) European Union, 2001-2026). PVGIS data may be reused provided the source is
acknowledged (JRC usage conditions; Commission Decision 2011/833/EU on reuse).
