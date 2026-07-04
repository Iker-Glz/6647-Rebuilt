package frc.robot;

/**
 Gracias ricky me daba hueva checar todos los puertos
 */
public enum Ports {
	
	INTAKE_CANCODER(-14, "6647_Mechanisms"),
	INTAKE_DEPLOY(-21, "rio"),
	INTAKE(-16, "rio"),
	INTAKE2(-23, "rio"),

	HOOD(-17, "6647_Mechanisms"),

	SHOOTER_FRONTLEFTF(22, "rio"),
	SHOOTER_BACKLEFT(20, "rio"),
	SHOOTER_FRONTRIGHTF(24, "rio"),
	SHOOTER_BACKRIGHTF(15, "rio"),

	SHOOTER_INDEXLEFT(18, "rio"),
	SHOOTER_INDEXRIGHTF(26, "rio"),
	
	INDEXER_TUBES(-26, "6647_Mechanisms"),

	CANDLE(-29, "6647_Mechanisms");

	public final int id;
	public final String bus;

	private Ports(int id, String bus) {
		this.id = id;
		this.bus = bus;
	}
}
