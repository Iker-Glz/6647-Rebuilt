package frc.robot;

/**
 Gracias ricky me daba hueva checar todos los puertos
 */
public enum Ports {
	
	INTAKE_CANCODER(14, "6647_Mechanisms"),
	INTAKE_DEPLOY(15, "6647_Mechanisms"),
	FUEL_ROLLERS(16, "6647_Mechanisms"),
	FUEL_ROLLERSF(18, "6647_Mechanisms"),

	HOOD(17, "6647_Mechanisms"),

	SHOOTER_FRONTLEFTF(20, "6647_Mechanisms"),
	SHOOTER_FRONTRIGHTF(21, "6647_Mechanisms"),
	SHOOTER_BACKLEFT(22, "6647_Mechanisms"),
	SHOOTER_BACKRIGHTF(23, "6647_Mechanisms"),

	SHOOTER_INDEXLEFT(24, "6647_Mechanisms"),
	SHOOTER_INDEXRIGHTF(25, "6647_Mechanisms"),
	
	INDEXER_TUBES(26, "6647_Mechanisms"),

	CANDLE(29, "6647_Mechanisms");

	public final int id;
	public final String bus;

	private Ports(int id, String bus) {
		this.id = id;
		this.bus = bus;
	}
}
