package frc.robot;

/**
 Gracias ricky me daba hueva checar todos los puertos
 */
public enum Ports {
	
	INTAKE_CANCODER(14, "rio"),
	INTAKE_DEPLOY(21, "rio"),
	INTAKE(22, "rio"),
	INTAKE2(23, "rio"),

	HOOD(28, "rio"),

	SHOOTER_FRONTLEFTF(15, "rio"),
	SHOOTER_BACKLEFT(16, "rio"),
	SHOOTER_FRONTRIGHTF(25, "rio"),
	SHOOTER_BACKRIGHTF(26, "rio"),

	SHOOTER_INDEXLEFT(20, "rio"),
	SHOOTER_INDEXRIGHTF(35, "rio"),
	
	INDEXER_TUBES(24, "rio"),

	CANDLE(-29, "6647_Mechanisms");

	public final int id;
	public final String bus;

	private Ports(int id, String bus) {
		this.id = id;
		this.bus = bus;
	}
}
