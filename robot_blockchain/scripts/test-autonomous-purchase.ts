import assert from "node:assert/strict";
import { network } from "hardhat";

async function expectRevert(action: () => Promise<unknown>) {
    await assert.rejects(action);
}

async function main() {
    const { ethers } = await network.connect();
    const [robot, cliente, proveedor] = await ethers.getSigners();

    const Token = await ethers.getContractFactory("RobotToken");
    const token: any = await Token.deploy(robot.address);
    await token.waitForDeployment();

    const Finance = await ethers.getContractFactory("RobotFinance");
    const finance: any = await Finance.deploy(await token.getAddress());
    await finance.waitForDeployment();

    const NFT = await ethers.getContractFactory("RobotNFT");
    const nft: any = await NFT.deploy();
    await nft.waitForDeployment();

    await (await finance.crearServicio(
        cliente.address,
        "Retrato de prueba",
        "Servicio para verificar la compra autonoma."
    )).wait();

    const ingreso = ethers.parseEther("500");
    await (await finance.registrarIngresoServicio(
        1,
        ingreso,
        "Ingreso de prueba"
    )).wait();

    const costoUnitario = ethers.parseEther("20");
    await (await finance.agregarMaterial(
        "Papel A4",
        1,
        3,
        costoUnitario,
        1,
        proveedor.address
    )).wait();

    const evaluacion = await finance.evaluarCompraMaterial("Papel A4");
    assert.equal(evaluacion[0], true, "Debe requerir compra.");
    assert.equal(evaluacion[1], 2n, "Debe comprar dos unidades.");
    assert.equal(evaluacion[2], ethers.parseEther("40"));

    await (await finance.autorizarCompraMaterial(1, "Papel A4")).wait();
    await (await token.approve(
        await finance.getAddress(),
        evaluacion[2]
    )).wait();
    await (await finance.comprarMaterial("Papel A4")).wait();

    const material = await finance.obtenerMaterial("Papel A4");
    const balance = await finance.obtenerBalance();
    const movimiento = await finance.obtenerUltimoMovimiento();

    assert.equal(material.cantidad, 3n, "El stock debe llegar al minimo.");
    assert.equal(balance[1], ethers.parseEther("40"));
    assert.equal(balance[2], ethers.parseEther("460"));
    assert.equal(await token.balanceOf(proveedor.address), ethers.parseEther("40"));
    assert.equal(movimiento.idServicio, 0n);
    assert.equal(movimiento.tipo, 1n, "El movimiento debe ser gasto.");
    assert.equal(movimiento.categoria, 2n, "La categoria debe ser materiales.");

    await expectRevert(() => finance.comprarMaterial("Papel A4"));
    await expectRevert(() => finance.evaluarCompraMaterial("Material inexistente"));

    await (await finance.agregarMaterial(
        "Marcador",
        0,
        2,
        ethers.parseEther("300"),
        1,
        proveedor.address
    )).wait();
    await expectRevert(() => finance.comprarMaterial("Marcador"));

    await (await finance.actualizarEstadoServicio(1, 2)).wait();
    await (await nft.emitirCertificado(
        cliente.address,
        1,
        "Certificado de prueba",
        "ipfs://certificado-prueba"
    )).wait();
    await (await finance.asociarNFTServicio(1, 1)).wait();

    const servicio = await finance.obtenerServicio(1);
    assert.equal(servicio.nftId, 1n);
    assert.equal(await nft.ownerOf(1), cliente.address);

    console.log("Pruebas de compra autonoma y NFT aprobadas.");
}

main().catch((error) => {
    console.error(error);
    process.exitCode = 1;
});
